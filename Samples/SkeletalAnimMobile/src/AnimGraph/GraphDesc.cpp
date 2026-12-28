#include <AnimGraph/GraphDesc.h>

namespace RAnimation
{
    bool IsGpuCapableNodeType(const std::string& type)
    {
        return type == "Root" || type == "ClipPlayer" || type == "TwoWayBlend" || type == "BlendSpace1D" ||
               type == "LayeredBlend" || type == "CrossfadeSelect" || type == "BlendSpace2D" || type == "AnimSlot" ||
               type == "AdditiveBlend" ||
               type == "IKChain" || type == "LookAt" || type == "TwistSolver";
    }

    bool IsKnownNodeType(const std::string& type)
    {
        return IsGpuCapableNodeType(type) || type == "FullBodyIK" || type == "SaveCachedPose" || type == "UseCachedPose" || type == "CpuOnly";
    }

    std::vector<int> FoldCpuOnly(GraphDesc& desc)
    {
        const int n = static_cast<int>(desc.Nodes.size());

        // Resolve chains of CpuOnly markers to their ultimate source and flag that source.
        std::vector<int> resolved(n, -1);
        for (int i = 0; i < n; ++i)
        {
            int cur = i;
            int guard = 0;
            while (cur >= 0 && cur < n && desc.Nodes[cur].Type == "CpuOnly" && guard++ < n)
            {
                cur = desc.Nodes[cur].FindInput("Source");
            }
            resolved[i] = cur;
            if (cur >= 0 && cur < n && cur != i)
            {
                desc.Nodes[cur].bForceCpu = true;
            }
        }

        // Rewire consumers (including the output node) past the markers.
        for (NodeDesc& node : desc.Nodes)
        {
            for (auto& [pin, src] : node.Inputs)
            {
                if (src >= 0 && src < n)
                {
                    src = resolved[src];
                }
            }
        }
        if (desc.OutputNode >= 0 && desc.OutputNode < n)
        {
            desc.OutputNode = resolved[desc.OutputNode];
        }

        // Compact away the markers.
        std::vector<int> remap(n, -1);
        GraphDesc folded;
        for (int i = 0; i < n; ++i)
        {
            if (desc.Nodes[i].Type == "CpuOnly")
            {
                continue;
            }
            remap[i] = folded.AddNode(desc.Nodes[i]);
        }
        for (NodeDesc& node : folded.Nodes)
        {
            for (auto& [pin, src] : node.Inputs)
            {
                src = (src >= 0 && src < n) ? remap[src] : -1;
            }
        }
        folded.OutputNode = (desc.OutputNode >= 0 && desc.OutputNode < n) ? remap[desc.OutputNode] : -1;
        desc = std::move(folded);
        return remap;
    }

    GraphDesc MakeSingleClipGraphDesc(int clipIndex, float playRate, bool looping, bool withIk)
    {
        GraphDesc desc;
        NodeDesc clip;
        clip.Type = "ClipPlayer";
        clip.ClipIndex = clipIndex;
        clip.PlayRate = playRate;
        clip.bLooping = looping;
        int curId = desc.AddNode(clip);

        if (withIk)
        {
            auto addIkChain = [&](const char* name, const char* chain, const char* target)
            {
                NodeDesc n;
                n.Type = "IKChain";
                n.Name = name;
                n.ChainName = chain;
                n.TargetName = target;
                n.IKAlpha = 1.0f;
                n.Inputs.emplace_back("Source", curId);
                curId = desc.AddNode(n);
            };
            addIkChain("IK_LeftLeg", "LeftLeg", "FootL");
            addIkChain("IK_RightLeg", "RightLeg", "FootR");

            // Parent-before-child topological order: LookAt rotates spine_02/spine_03, so it MUST evaluate
            // BEFORE LeftArm/RightArm; otherwise upper-torso gaze yaw displaces solved hands off walls/props!
            NodeDesc look;
            look.Type = "LookAt";
            look.Name = "IK_LookAt";
            look.ChainName = "LookAt";
            look.TargetName = "LookAt";
            look.IKAlpha = 1.0f;
            look.Inputs.emplace_back("Source", curId);
            curId = desc.AddNode(look);

            addIkChain("IK_LeftArm", "LeftArm", "HandL");
            addIkChain("IK_RightArm", "RightArm", "HandR");

            NodeDesc twist;
            twist.Type = "TwistSolver";
            twist.Name = "IK_Twist";
            twist.IKAlpha = 1.0f;
            twist.Inputs.emplace_back("Source", curId);
            curId = desc.AddNode(twist);
        }

        NodeDesc root;
        root.Type = "Root";
        root.Inputs.emplace_back("Result", curId);
        desc.OutputNode = desc.AddNode(root);
        return desc;
    }
} // namespace RAnimation
