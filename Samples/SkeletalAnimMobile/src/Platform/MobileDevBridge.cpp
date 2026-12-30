#include <Platform/MobileDevBridge.h>

#include <chrono>
#include <filesystem>
#include <fstream>

#include <fmt/format.h>
#include <nlohmann/json.hpp>

#include <Platform/AssetVFS.h>
#include <Platform/HttpClient.h>

namespace RAnimation
{
    using Json = nlohmann::json;

    namespace
    {
        std::string UrlEncodeRelPath(const std::string& relPath)
        {
            std::string out;
            out.reserve(relPath.size() + 16);
            for (unsigned char c : relPath)
            {
                if ((c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9') ||
                    c == '/' || c == '.' || c == '_' || c == '-' || c == '~')
                {
                    out.push_back(static_cast<char>(c));
                }
                else
                {
                    out += fmt::format("%{:02X}", static_cast<unsigned int>(c));
                }
            }
            return out;
        }
    } // namespace

    MobileDevBridge::~MobileDevBridge()
    {
        Stop();
    }

    void MobileDevBridge::Start()
    {
        if (mRunning.exchange(true))
        {
            return;
        }
        mThread = std::thread([this]() { workerLoop(); });
    }

    void MobileDevBridge::Stop()
    {
        {
            std::lock_guard<std::mutex> lock(mMutex);
            if (!mRunning.exchange(false))
            {
                return;
            }
        }
        mCv.notify_all();
        if (mThread.joinable())
        {
            mThread.join();
        }
        std::lock_guard<std::mutex> lock(mMutex);
        mIncoming.clear();
        mOutgoing.clear();
        mBackgroundUploadFailed = false;
        mBackgroundUploadError.clear();
    }

    void MobileDevBridge::SetPaused(bool paused)
    {
        {
            std::lock_guard<std::mutex> lock(mMutex);
            mPaused.store(paused);
        }
        mCv.notify_all();
    }

    bool MobileDevBridge::PopCommand(RemoteDevCommand& outCmd)
    {
        std::lock_guard<std::mutex> lock(mMutex);
        if (mIncoming.empty())
        {
            return false;
        }
        outCmd = std::move(mIncoming.front());
        mIncoming.pop_front();
        return true;
    }

    void MobileDevBridge::SubmitReport(int commandId, std::string jsonReport)
    {
        {
            std::lock_guard<std::mutex> lock(mMutex);
            OutgoingTask task{};
            task.commandId = commandId;
            task.jsonReport = std::move(jsonReport);
            mOutgoing.push_back(std::move(task));
        }
        mCv.notify_all();
    }

    void MobileDevBridge::UploadFileAndReport(int commandId,
                                              std::string localFilePath,
                                              std::string uploadRelPath,
                                              std::string jsonReportTemplate)
    {
        {
            std::lock_guard<std::mutex> lock(mMutex);
            OutgoingTask task{};
            task.commandId = commandId;
            task.localFilePath = std::move(localFilePath);
            task.uploadRelPath = std::move(uploadRelPath);
            task.jsonReport = std::move(jsonReportTemplate);
            mOutgoing.push_back(std::move(task));
        }
        mCv.notify_all();
    }

    bool MobileDevBridge::ConsumeBackgroundUploadFailure(std::string& outError)
    {
        std::lock_guard<std::mutex> lock(mMutex);
        if (!mBackgroundUploadFailed)
        {
            return false;
        }
        outError = std::move(mBackgroundUploadError);
        mBackgroundUploadFailed = false;
        mBackgroundUploadError.clear();
        return true;
    }

    void MobileDevBridge::workerLoop()
    {
        int backoffMs = 200;
        while (mRunning.load())
        {
            if (mPaused.load())
            {
                std::unique_lock<std::mutex> lock(mMutex);
                mCv.wait_for(lock, std::chrono::milliseconds(500), [this]() {
                    return !mRunning.load() || !mPaused.load();
                });
                continue;
            }

            const RemoteSyncStatus rs = AssetVFS::Get().GetRemoteStatus();
            std::string baseUrl = rs.serverUrl;
            while (!baseUrl.empty() && baseUrl.back() == '/')
            {
                baseUrl.pop_back();
            }

            if (!rs.enabled || baseUrl.empty())
            {
                std::unique_lock<std::mutex> lock(mMutex);
                mCv.wait_for(lock, std::chrono::milliseconds(500), [this]() { return !mRunning.load(); });
                continue;
            }

            // 1. Drain outgoing reports / screenshot uploads first
            while (mRunning.load())
            {
                OutgoingTask task{};
                {
                    std::lock_guard<std::mutex> lock(mMutex);
                    if (mOutgoing.empty()) break;
                    task = std::move(mOutgoing.front());
                    mOutgoing.pop_front();
                }

                std::string finalReport = task.jsonReport;
                if (!task.localFilePath.empty() && !task.uploadRelPath.empty())
                {
                    bool uploaded = false;
                    std::string uploadErr;
                    std::vector<uint8_t> bytes;
                    bool fileReadOk = false;
                    {
                        std::ifstream is(task.localFilePath, std::ios::binary | std::ios::ate);
                        if (is.is_open())
                        {
                            const std::streamsize sz = is.tellg();
                            is.seekg(0, std::ios::beg);
                            if (sz > 0)
                            {
                                bytes.resize(static_cast<size_t>(sz));
                                is.read(reinterpret_cast<char*>(bytes.data()), sz);
                            }
                            fileReadOk = is.good() || sz == 0;
                        }
                    } // Close ifstream BEFORE removing temp file (mandatory on Windows).

                    if (fileReadOk)
                    {
                        int status = 0;
                        const std::string upUrl = baseUrl + "/uploads/" + UrlEncodeRelPath(task.uploadRelPath);
                        uploaded = HttpPut(upUrl, bytes.data(), bytes.size(), "image/png", 5000, status, uploadErr) &&
                                   status >= 200 && status < 300;
                        std::error_code ec;
                        std::filesystem::remove(task.localFilePath, ec);
                    }
                    else
                    {
                        uploadErr = "capture file not found: " + task.localFilePath;
                    }

                    if (!uploaded && task.commandId <= 0)
                    {
                        std::lock_guard<std::mutex> lock(mMutex);
                        mBackgroundUploadFailed = true;
                        mBackgroundUploadError = uploadErr.empty() ? "upload failed" : uploadErr;
                    }
                    try
                    {
                        Json j = Json::parse(finalReport);
                        j["uploaded"] = uploaded;
                        j["uploadPath"] = task.uploadRelPath;
                        if (!uploaded)
                        {
                            j["ok"] = false;
                            j["error"] = uploadErr;
                        }
                        finalReport = j.dump();
                    }
                    catch (...)
                    {
                    }
                }

                if (task.commandId > 0)
                {
                    int repStatus = 0;
                    std::string repErr;
                    const std::string repUrl = baseUrl + "/control/report/" + std::to_string(task.commandId);
                    HttpPut(repUrl,
                            reinterpret_cast<const uint8_t*>(finalReport.data()),
                            finalReport.size(),
                            "application/json",
                            2000,
                            repStatus,
                            repErr);
                }
            }

            // 2. Poll next incoming command from PC file_server
            std::vector<uint8_t> body;
            int status = 0;
            std::string err;
            const bool ok = HttpGet(baseUrl + "/control/next", 500, body, status, err);
            if (ok && status == 200 && !body.empty())
            {
                backoffMs = 120;
                try
                {
                    const std::string raw(reinterpret_cast<const char*>(body.data()), body.size());
                    Json j = Json::parse(raw);
                    RemoteDevCommand cmd{};
                    cmd.id = j.value("id", 0);
                    cmd.cmd = j.value("cmd", std::string());
                    cmd.rawJson = raw;
                    if (cmd.id > 0 && !cmd.cmd.empty())
                    {
                        std::lock_guard<std::mutex> lock(mMutex);
                        mIncoming.push_back(std::move(cmd));
                    }
                }
                catch (...)
                {
                }
            }
            else if (ok && status == 204)
            {
                backoffMs = 150;
            }
            else
            {
                backoffMs = (backoffMs < 1000) ? 1000 : std::min(backoffMs * 2, 3000);
            }

            std::unique_lock<std::mutex> lock(mMutex);
            mCv.wait_for(lock, std::chrono::milliseconds(backoffMs), [this]() {
                return !mRunning.load() || !mOutgoing.empty();
            });
        }
    }
} // namespace RAnimation
