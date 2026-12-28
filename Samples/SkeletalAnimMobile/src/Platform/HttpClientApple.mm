#ifdef __APPLE__

#import <Foundation/Foundation.h>
#include <Platform/HttpClient.h>

#include <cstring>

namespace RAnimation
{
    namespace
    {
        bool RunAppleRequest(NSString* method,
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
            @autoreleasepool
            {
                NSString* urlStr = [NSString stringWithUTF8String:url.c_str()];
                NSURL* nsUrl = [NSURL URLWithString:urlStr];
                if (!nsUrl)
                {
                    outError = "invalid URL: " + url;
                    return false;
                }

                NSMutableURLRequest* req = [NSMutableURLRequest requestWithURL:nsUrl];
                req.HTTPMethod = method;
                req.cachePolicy = NSURLRequestReloadIgnoringLocalCacheData;
                const NSTimeInterval timeoutSec = (timeoutMs > 100 ? timeoutMs : 100) / 1000.0;
                req.timeoutInterval = timeoutSec;

                if (contentType != nullptr && contentType[0] != '\0')
                {
                    [req setValue:[NSString stringWithUTF8String:contentType] forHTTPHeaderField:@"Content-Type"];
                }
                if (bodyData != nullptr && bodySize > 0)
                {
                    req.HTTPBody = [NSData dataWithBytes:bodyData length:bodySize];
                }

                NSURLSessionConfiguration* cfg = [NSURLSessionConfiguration ephemeralSessionConfiguration];
                cfg.timeoutIntervalForRequest = timeoutSec;
                cfg.timeoutIntervalForResource = timeoutSec * 4.0;
                NSURLSession* session = [NSURLSession sessionWithConfiguration:cfg];

                dispatch_semaphore_t sem = dispatch_semaphore_create(0);
                __block NSData* respData = nil;
                __block NSURLResponse* respObj = nil;
                __block NSError* respErr = nil;

                NSURLSessionDataTask* task =
                        [session dataTaskWithRequest:req
                                   completionHandler:^(NSData* data, NSURLResponse* response, NSError* error) {
                                       respData = data;
                                       respObj = response;
                                       respErr = error;
                                       dispatch_semaphore_signal(sem);
                                   }];
                [task resume];
                dispatch_semaphore_wait(sem, DISPATCH_TIME_FOREVER);
                [session finishTasksAndInvalidate];

                if (respErr != nil)
                {
                    outError = respErr.localizedDescription.UTF8String ?: "NSURLSession error";
                    return false;
                }

                if ([respObj isKindOfClass:[NSHTTPURLResponse class]])
                {
                    NSHTTPURLResponse* httpResp = (NSHTTPURLResponse*)respObj;
                    outStatusCode = (int)httpResp.statusCode;
                }

                if (outBody != nullptr)
                {
                    outBody->clear();
                    if (respData != nil && respData.length > 0)
                    {
                        outBody->resize(respData.length);
                        std::memcpy(outBody->data(), respData.bytes, respData.length);
                    }
                }
                return true;
            }
        }
    } // namespace

    bool HttpGet(const std::string& url,
                 int timeoutMs,
                 std::vector<uint8_t>& outBody,
                 int& outStatusCode,
                 std::string& outError)
    {
        return RunAppleRequest(@"GET", url, nullptr, 0, nullptr, timeoutMs, &outBody, outStatusCode, outError);
    }

    bool HttpPut(const std::string& url,
                 const uint8_t* data,
                 size_t size,
                 const char* contentType,
                 int timeoutMs,
                 int& outStatusCode,
                 std::string& outError)
    {
        return RunAppleRequest(@"PUT", url, data, size, contentType, timeoutMs, nullptr, outStatusCode, outError);
    }
} // namespace RAnimation

#endif // __APPLE__
