#pragma once
#include <algorithm>
#include <memory>
#include <string>
#include <string_view>
#include <vector>

#include <Model/AnimChannel.h>

namespace RAnimation
{
    struct AnimClipMarker
    {
        int frame = 0;
        float timeSec = 0.0f;
        std::string name;
    };

    class AnimClip
    {
    public:
        void AddChannel(std::shared_ptr<AnimChannel> channel);
        const std::vector<std::shared_ptr<AnimChannel>>& GetChannels() const;

        std::string GetClipName() const;
        float GetClipDuration() const;
        float GetClipTicksPerSecond() const;
        bool GetClipLoop() const { return mLoop; }
        void SetClipLoop(bool loop) { mLoop = loop; }

        bool HasRootMotion() const { return mHasRootMotion; }
        void SetHasRootMotion(bool v) { mHasRootMotion = v; }
        const std::string& GetOverlayMask() const { return mOverlayMask; }
        void SetOverlayMask(std::string mask) { mOverlayMask = std::move(mask); }
        const std::vector<AnimClipMarker>& GetMarkers() const { return mMarkers; }
        void SetMarkers(std::vector<AnimClipMarker> markers) { mMarkers = std::move(markers); }

        // Finds first marker matching `name` (case-insensitive); returns -1.0f if absent.
        float FindMarkerTimeSec(std::string_view name) const
        {
            for (const AnimClipMarker& m : mMarkers)
            {
                if (m.name.size() == name.size())
                {
                    bool eq = true;
                    for (size_t i = 0; i < name.size(); ++i)
                    {
                        const char a = (m.name[i] >= 'A' && m.name[i] <= 'Z') ? static_cast<char>(m.name[i] + 32) : m.name[i];
                        const char b = (name[i] >= 'A' && name[i] <= 'Z') ? static_cast<char>(name[i] + 32) : name[i];
                        if (a != b) { eq = false; break; }
                    }
                    if (eq) return m.timeSec;
                }
            }
            return -1.0f;
        }

        void SetClipName(std::string name);
        void SetClipDuration(float duration);
        void SetClipTicksPerSecond(float ticksPerSecond);

    private:
        std::string mClipName;
        double mClipDuration = 0.0f;
        double mClipTicksPerSecond = 0.0f;
        bool mLoop = true; // authoring hint from the clips json; runtime looping lives on the graph node
        bool mHasRootMotion = false;
        std::string mOverlayMask;
        std::vector<AnimClipMarker> mMarkers;

        std::vector<std::shared_ptr<AnimChannel>> mAnimChannels{};
    };
} // namespace RAnimation
