#pragma once

#include <atomic>
#include <condition_variable>
#include <deque>
#include <mutex>
#include <string>
#include <thread>

namespace RAnimation
{
    struct RemoteDevCommand
    {
        int id = 0;
        std::string cmd;
        std::string rawJson;
    };

    // Lightweight non-blocking background HTTP polling bridge to Tools/MobileBuild/file_server.py.
    // Lets the development PC drive the live app (iPhone or Windows), inject inputs, read telemetry,
    // and pull back rendered PNG screenshots via HTTP PUT without blocking the render thread.
    class MobileDevBridge final
    {
    public:
        MobileDevBridge() = default;
        ~MobileDevBridge();

        void Start();
        void Stop();
        void SetPaused(bool paused);

        bool PopCommand(RemoteDevCommand& outCmd);
        void SubmitReport(int commandId, std::string jsonReport);
        void UploadFileAndReport(int commandId,
                                 std::string localFilePath,
                                 std::string uploadRelPath,
                                 std::string jsonReportTemplate);
        bool ConsumeBackgroundUploadFailure(std::string& outError);

    private:
        struct OutgoingTask
        {
            int commandId = 0;
            std::string localFilePath;
            std::string uploadRelPath;
            std::string jsonReport;
        };

        void workerLoop();

        std::atomic<bool> mRunning{false};
        std::atomic<bool> mPaused{false};
        std::thread mThread;

        std::mutex mMutex;
        std::condition_variable mCv;
        std::deque<RemoteDevCommand> mIncoming;
        std::deque<OutgoingTask> mOutgoing;
        bool mBackgroundUploadFailed = false;
        std::string mBackgroundUploadError;
    };
} // namespace RAnimation
