#ifdef _WIN32

#include <Platform/HttpClient.h>

#ifndef WIN32_LEAN_AND_MEAN
#    define WIN32_LEAN_AND_MEAN
#endif
#include <windows.h>
#include <winhttp.h>

#include <fmt/format.h>

namespace RAnimation
{
    namespace
    {
        std::wstring Utf8ToWide(const std::string& s)
        {
            if (s.empty())
            {
                return {};
            }
            const int len = MultiByteToWideChar(CP_UTF8, 0, s.c_str(), static_cast<int>(s.size()), nullptr, 0);
            std::wstring w(static_cast<size_t>(std::max(0, len)), L'\0');
            if (len > 0)
            {
                MultiByteToWideChar(CP_UTF8, 0, s.c_str(), static_cast<int>(s.size()), w.data(), len);
            }
            return w;
        }

        struct ParsedUrl
        {
            std::wstring host;
            std::wstring path;
            INTERNET_PORT port = 80;
            bool isHttps = false;
        };

        bool CrackUrl(const std::string& url, ParsedUrl& out, std::string& outError)
        {
            const std::wstring wurl = Utf8ToWide(url);
            URL_COMPONENTS uc{};
            uc.dwStructSize = sizeof(uc);
            wchar_t hostBuf[256] = {};
            wchar_t pathBuf[2048] = {};
            uc.lpszHostName = hostBuf;
            uc.dwHostNameLength = static_cast<DWORD>(std::size(hostBuf));
            uc.lpszUrlPath = pathBuf;
            uc.dwUrlPathLength = static_cast<DWORD>(std::size(pathBuf));

            if (!WinHttpCrackUrl(wurl.c_str(), static_cast<DWORD>(wurl.size()), 0, &uc))
            {
                outError = fmt::format("WinHttpCrackUrl failed ({})", GetLastError());
                return false;
            }
            out.host.assign(uc.lpszHostName, uc.dwHostNameLength);
            out.path.assign(uc.lpszUrlPath, uc.dwUrlPathLength);
            if (out.path.empty())
            {
                out.path = L"/";
            }
            out.port = uc.nPort;
            out.isHttps = (uc.nScheme == INTERNET_SCHEME_HTTPS);
            return true;
        }

        bool RunRequest(const wchar_t* verb,
                        const std::string& url,
                        const uint8_t* bodyData,
                        size_t bodySize,
                        const char* contentType,
                        int timeoutMs,
                        std::vector<uint8_t>* outBody,
                        int& outStatusCode,
                        std::string& outError)
        {
            outStatusCode = 0;
            ParsedUrl pu{};
            if (!CrackUrl(url, pu, outError))
            {
                return false;
            }

            HINTERNET hSession = WinHttpOpen(L"RAnimationMobile/1.0",
                                             WINHTTP_ACCESS_TYPE_NO_PROXY,
                                             WINHTTP_NO_PROXY_NAME,
                                             WINHTTP_NO_PROXY_BYPASS,
                                             0);
            if (!hSession)
            {
                outError = fmt::format("WinHttpOpen failed ({})", GetLastError());
                return false;
            }

            const int clampedTimeout = std::max(100, timeoutMs);
            WinHttpSetTimeouts(hSession, clampedTimeout, clampedTimeout, clampedTimeout, clampedTimeout);

            HINTERNET hConnect = WinHttpConnect(hSession, pu.host.c_str(), pu.port, 0);
            if (!hConnect)
            {
                outError = fmt::format("WinHttpConnect failed ({})", GetLastError());
                WinHttpCloseHandle(hSession);
                return false;
            }

            const DWORD flags = pu.isHttps ? WINHTTP_FLAG_SECURE : 0;
            HINTERNET hRequest = WinHttpOpenRequest(hConnect,
                                                    verb,
                                                    pu.path.c_str(),
                                                    nullptr,
                                                    WINHTTP_NO_REFERER,
                                                    WINHTTP_DEFAULT_ACCEPT_TYPES,
                                                    flags);
            if (!hRequest)
            {
                outError = fmt::format("WinHttpOpenRequest failed ({})", GetLastError());
                WinHttpCloseHandle(hConnect);
                WinHttpCloseHandle(hSession);
                return false;
            }

            std::wstring headers;
            if (contentType != nullptr && contentType[0] != '\0')
            {
                headers = L"Content-Type: " + Utf8ToWide(contentType) + L"\r\n";
            }

            const BOOL sent = WinHttpSendRequest(hRequest,
                                                 headers.empty() ? WINHTTP_NO_ADDITIONAL_HEADERS : headers.c_str(),
                                                 headers.empty() ? 0 : static_cast<DWORD>(headers.size()),
                                                 const_cast<uint8_t*>(bodyData),
                                                 static_cast<DWORD>(bodySize),
                                                 static_cast<DWORD>(bodySize),
                                                 0);
            if (!sent || !WinHttpReceiveResponse(hRequest, nullptr))
            {
                outError = fmt::format("WinHttp request failed ({})", GetLastError());
                WinHttpCloseHandle(hRequest);
                WinHttpCloseHandle(hConnect);
                WinHttpCloseHandle(hSession);
                return false;
            }

            DWORD statusCode = 0;
            DWORD statusSize = sizeof(statusCode);
            WinHttpQueryHeaders(hRequest,
                                WINHTTP_QUERY_STATUS_CODE | WINHTTP_QUERY_FLAG_NUMBER,
                                WINHTTP_HEADER_NAME_BY_INDEX,
                                &statusCode,
                                &statusSize,
                                WINHTTP_NO_HEADER_INDEX);
            outStatusCode = static_cast<int>(statusCode);

            if (outBody != nullptr)
            {
                outBody->clear();
                for (;;)
                {
                    DWORD avail = 0;
                    if (!WinHttpQueryDataAvailable(hRequest, &avail))
                    {
                        outError = fmt::format("WinHttpQueryDataAvailable failed ({})", GetLastError());
                        WinHttpCloseHandle(hRequest);
                        WinHttpCloseHandle(hConnect);
                        WinHttpCloseHandle(hSession);
                        return false;
                    }
                    if (avail == 0)
                    {
                        break;
                    }
                    const size_t prev = outBody->size();
                    outBody->resize(prev + avail);
                    DWORD readBytes = 0;
                    if (!WinHttpReadData(hRequest, outBody->data() + prev, avail, &readBytes))
                    {
                        outError = fmt::format("WinHttpReadData failed ({})", GetLastError());
                        WinHttpCloseHandle(hRequest);
                        WinHttpCloseHandle(hConnect);
                        WinHttpCloseHandle(hSession);
                        return false;
                    }
                    outBody->resize(prev + readBytes);
                }
            }

            WinHttpCloseHandle(hRequest);
            WinHttpCloseHandle(hConnect);
            WinHttpCloseHandle(hSession);
            return true;
        }
    } // namespace

    bool HttpGet(const std::string& url,
                 int timeoutMs,
                 std::vector<uint8_t>& outBody,
                 int& outStatusCode,
                 std::string& outError)
    {
        return RunRequest(L"GET", url, nullptr, 0, nullptr, timeoutMs, &outBody, outStatusCode, outError);
    }

    bool HttpPut(const std::string& url,
                 const uint8_t* data,
                 size_t size,
                 const char* contentType,
                 int timeoutMs,
                 int& outStatusCode,
                 std::string& outError)
    {
        return RunRequest(L"PUT", url, data, size, contentType, timeoutMs, nullptr, outStatusCode, outError);
    }
} // namespace RAnimation

#endif // _WIN32
