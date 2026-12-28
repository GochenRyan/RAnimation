#include <Editor/AnimGraph/EditorGraph.h>

#include <algorithm>
#include <cmath>
#include <functional>
#include <limits>
#include <map>
#include <set>

#include <fmt/format.h>

#include <AnimGraph/GraphBaker.h>
#include <Editor/AnimGraph/GraphModel.h>

namespace RAnimation
{
    namespace
    {
        const PinDesc* FindPin(const std::vector<PinDesc>& pins, const std::string& name)
        {
            for (const PinDesc& p : pins)
            {
                if (p.Name == name)
                {
                    return &p;
                }
            }
            return nullptr;
        }
    } // namespace

    int EditorGraph::AddNode(const std::string& Type, float X, float Y)
    {
        const NodeTypeDesc* desc = FindNodeType(Type);
        EditorNode node;
        node.Id = NextId++;
        node.Type = Type;
        node.PosX = X;
        node.PosY = Y;
        node.Param = desc != nullptr ? desc->ParamDefault : 0.0f;
        Nodes.push_back(node);
        return node.Id;
    }

    EditorNode* EditorGraph::FindNode(int Id)
    {
        for (EditorNode& n : Nodes)
        {
            if (n.Id == Id)
            {
                return &n;
            }
        }
        return nullptr;
    }

    const EditorNode* EditorGraph::FindNode(int Id) const
    {
        for (const EditorNode& n : Nodes)
        {
            if (n.Id == Id)
            {
                return &n;
            }
        }
        return nullptr;
    }

    const EditorLink* EditorGraph::FindLinkTo(int ToNode, const std::string& ToPin) const
    {
        for (const EditorLink& l : Links)
        {
            if (l.ToNode == ToNode && l.ToPin == ToPin)
            {
                return &l;
            }
        }
        return nullptr;
    }

    EditorGraph::LinkCheck EditorGraph::CanCreateLink(int FromNode, const std::string& FromPin, int ToNode, const std::string& ToPin) const
    {
        LinkCheck check;
        const EditorNode* from = FindNode(FromNode);
        const EditorNode* to = FindNode(ToNode);
        if (from == nullptr || to == nullptr)
        {
            check.Reason = "unknown node";
            return check;
        }
        if (FromNode == ToNode)
        {
            check.Reason = "cannot connect a node to itself";
            return check;
        }
        const NodeTypeDesc* fromType = FindNodeType(from->Type);
        const NodeTypeDesc* toType = FindNodeType(to->Type);
        if (fromType == nullptr || toType == nullptr)
        {
            check.Reason = "unknown node type";
            return check;
        }
        const PinDesc* out = FindPin(fromType->Outputs, FromPin);
        const PinDesc* in = FindPin(toType->Inputs, ToPin);
        if (out == nullptr)
        {
            check.Reason = fmt::format("{} has no output '{}'", from->Type, FromPin);
            return check;
        }
        if (in == nullptr)
        {
            check.Reason = fmt::format("{} has no input '{}'", to->Type, ToPin);
            return check;
        }
        if (out->Type != in->Type)
        {
            check.Reason = fmt::format("pin types differ ({} -> {})", PinTypeName(out->Type), PinTypeName(in->Type));
            return check;
        }
        if (WouldCreateCycle(FromNode, ToNode))
        {
            check.Reason = "would create a cycle";
            return check;
        }
        check.bOk = true;
        return check;
    }

    int EditorGraph::AddLink(int FromNode, const std::string& FromPin, int ToNode, const std::string& ToPin)
    {
        if (!CanCreateLink(FromNode, FromPin, ToNode, ToPin).bOk)
        {
            return -1;
        }
        // An input accepts one link: replace the existing one.
        Links.erase(std::remove_if(Links.begin(), Links.end(), [&](const EditorLink& l) { return l.ToNode == ToNode && l.ToPin == ToPin; }),
                    Links.end());
        EditorLink link;
        link.Id = NextId++;
        link.FromNode = FromNode;
        link.FromPin = FromPin;
        link.ToNode = ToNode;
        link.ToPin = ToPin;
        Links.push_back(link);
        return link.Id;
    }

    void EditorGraph::RemoveLink(int LinkId)
    {
        Links.erase(std::remove_if(Links.begin(), Links.end(), [&](const EditorLink& l) { return l.Id == LinkId; }), Links.end());
    }

    void EditorGraph::RemoveNode(int NodeId)
    {
        Links.erase(std::remove_if(Links.begin(), Links.end(), [&](const EditorLink& l) { return l.FromNode == NodeId || l.ToNode == NodeId; }),
                    Links.end());
        Nodes.erase(std::remove_if(Nodes.begin(), Nodes.end(), [&](const EditorNode& n) { return n.Id == NodeId; }), Nodes.end());
    }

    bool EditorGraph::WouldCreateCycle(int FromNode, int ToNode) const
    {
        // Does ToNode already feed (directly or indirectly) into FromNode? Walk from FromNode along its inputs.
        std::vector<int> stack = {FromNode};
        std::vector<int> seen;
        while (!stack.empty())
        {
            const int cur = stack.back();
            stack.pop_back();
            if (cur == ToNode)
            {
                return true;
            }
            if (std::find(seen.begin(), seen.end(), cur) != seen.end())
            {
                continue;
            }
            seen.push_back(cur);
            for (const EditorLink& l : Links)
            {
                if (l.ToNode == cur)
                {
                    stack.push_back(l.FromNode);
                }
            }
            // UseCachedPose depends on its SaveCachedPose (virtual edge)
            if (const EditorNode* n = FindNode(cur); n != nullptr && n->Type == "UseCachedPose")
            {
                for (const EditorNode& other : Nodes)
                {
                    if (other.Type == "SaveCachedPose" && other.CacheName == n->CacheName)
                    {
                        stack.push_back(other.Id);
                    }
                }
            }
        }
        return false;
    }

    std::vector<std::string> EditorGraph::Validate(int clipCount) const
    {
        std::vector<std::string> errors;
        int rootCount = 0;
        for (const EditorNode& n : Nodes)
        {
            if (FindNodeType(n.Type) == nullptr)
            {
                errors.push_back(fmt::format("node {}: unknown type '{}'", n.Id, n.Type));
            }
            if (n.Type == "Root")
            {
                ++rootCount;
            }
            if (n.Type == "CpuOnly" && FindLinkTo(n.Id, "Source") == nullptr)
            {
                errors.push_back(fmt::format("node {} (CpuOnly): Source is not connected", n.Id));
            }
        }
        if (rootCount != 1)
        {
            errors.push_back(fmt::format("graph must have exactly one Root (found {})", rootCount));
        }
        if (!errors.empty())
        {
            return errors;
        }

        GraphDesc desc = ToGraphDesc();
        FoldCpuOnly(desc);
        const std::vector<std::string> bakerErrors = GraphBaker::Validate(desc, clipCount);
        errors.insert(errors.end(), bakerErrors.begin(), bakerErrors.end());
        return errors;
    }

    GraphDesc EditorGraph::ToGraphDesc(std::vector<int>* outIdByIndex) const
    {
        GraphDesc desc;
        std::map<int, int> indexById;
        for (size_t i = 0; i < Nodes.size(); ++i)
        {
            indexById[Nodes[i].Id] = static_cast<int>(i);
        }
        if (outIdByIndex != nullptr)
        {
            outIdByIndex->clear();
        }

        for (const EditorNode& n : Nodes)
        {
            NodeDesc d;
            d.Type = n.Type;
            d.Name = n.Name;
            d.ClipIndex = n.ClipIndex;
            d.ClipName = n.ClipName;
            d.CacheName = n.CacheName;
            d.SlotName = n.SlotName;
            d.MaskRoot = n.MaskRoot;
            d.BlendDepth = n.BlendDepth;
            d.ActiveIndex = n.ActiveIndex;
            d.BlendTimeSec = n.BlendTimeSec;
            d.InputNames = n.InputNames;
            d.Param2 = n.Param2;
            d.bWrapX = n.bWrapX;
            d.SamplePositions2 = n.SamplePositions2;
            d.bLooping = n.bLooping;
            d.AdditiveSpace = n.AdditiveSpace.empty() ? "Local" : n.AdditiveSpace;
            d.ChainName = n.ChainName;
            d.TargetName = n.TargetName;
            d.SolverName = n.SolverName;
            const bool isIkNode = (n.Type == "IKChain" || n.Type == "LookAt" || n.Type == "FullBodyIK" || n.Type == "TwistSolver");
            if (n.Type == "ClipPlayer")
            {
                d.PlayRate = n.Param; // the editor's Rate slider IS the runtime PlayRate
                d.Param = 0.0f;
            }
            else if (isIkNode)
            {
                d.IKAlpha = n.Param;
                d.Param = 0.0f;
            }
            else
            {
                d.Param = n.Param;
            }
            if (n.Type == "BlendSpace2D" && d.SamplePositions2.empty())
            {
                d.SamplePositions2 = {0.0f, 0.0f, 0.0f, 1.0f, 180.0f, 1.0f}; // idle, forward, backward
            }
            if (n.Type == "BlendSpace1D")
            {
                // Three evenly spaced samples on [0, 1]; the pins decide how many are actually connected.
                d.SamplePositions = {0.0f, 0.5f, 1.0f};
            }
            for (const EditorLink& l : Links)
            {
                if (l.ToNode == n.Id)
                {
                    const auto it = indexById.find(l.FromNode);
                    d.Inputs.emplace_back(l.ToPin, it != indexById.end() ? it->second : -1);
                }
            }
            desc.AddNode(d);
            if (outIdByIndex != nullptr)
            {
                outIdByIndex->push_back(n.Id);
            }
            if (n.Type == "Root")
            {
                desc.OutputNode = static_cast<int>(desc.Nodes.size()) - 1;
            }
        }
        return desc;
    }

    GraphLayout EditorGraph::ToLayout() const
    {
        GraphLayout layout;
        for (const EditorNode& n : Nodes)
        {
            layout.NodePos.emplace_back(n.PosX, n.PosY);
        }
        return layout;
    }

    void EditorGraph::FromGraphDesc(const GraphDesc& desc, const GraphLayout& layout)
    {
        Nodes.clear();
        Links.clear();
        NextId = 1;
        std::vector<int> idByIndex(desc.Nodes.size(), 0);
        for (size_t i = 0; i < desc.Nodes.size(); ++i)
        {
            const NodeDesc& d = desc.Nodes[i];
            EditorNode n;
            n.Id = NextId++;
            n.Type = d.Type;
            n.Name = d.Name;
            n.ClipIndex = d.ClipIndex;
            n.ClipName = d.ClipName;
            n.CacheName = d.CacheName;
            n.SlotName = d.SlotName;
            n.MaskRoot = d.MaskRoot;
            n.BlendDepth = d.BlendDepth;
            n.ActiveIndex = d.ActiveIndex;
            n.BlendTimeSec = d.BlendTimeSec;
            n.InputNames = d.InputNames;
            n.Param2 = d.Param2;
            n.bWrapX = d.bWrapX;
            n.SamplePositions2 = d.SamplePositions2;
            n.bLooping = d.bLooping;
            n.AdditiveSpace = d.AdditiveSpace.empty() ? "Local" : d.AdditiveSpace;
            n.ChainName = d.ChainName;
            n.TargetName = d.TargetName;
            n.SolverName = d.SolverName;
            const bool isIkNode = (d.Type == "IKChain" || d.Type == "LookAt" || d.Type == "FullBodyIK" || d.Type == "TwistSolver");
            n.Param = d.Type == "ClipPlayer" ? d.PlayRate : (isIkNode ? d.IKAlpha : d.Param);
            if (i < layout.NodePos.size())
            {
                n.PosX = layout.NodePos[i].x;
                n.PosY = layout.NodePos[i].y;
            }
            else
            {
                n.PosX = 80.0f + 260.0f * static_cast<float>(i % 4);
                n.PosY = 80.0f + 180.0f * static_cast<float>(i / 4);
            }
            idByIndex[i] = n.Id;
            Nodes.push_back(n);
        }
        for (size_t i = 0; i < desc.Nodes.size(); ++i)
        {
            for (const auto& [pin, src] : desc.Nodes[i].Inputs)
            {
                if (src < 0 || static_cast<size_t>(src) >= desc.Nodes.size())
                {
                    continue;
                }
                EditorLink l;
                l.Id = NextId++;
                l.FromNode = idByIndex[static_cast<size_t>(src)];
                l.FromPin = "Pose";
                l.ToNode = idByIndex[i];
                l.ToPin = pin;
                Links.push_back(l);
            }
        }
    }

    void EditorGraph::SyncToAsset(AnimGraphAsset& asset) const
    {
        asset.EditorDesc = ToGraphDesc();
        asset.Layout = ToLayout();
        asset.Finalize();
    }

    namespace
    {
        glm::vec2 EstimateAnimNodeSize(const EditorNode& n)
        {
            const NodeTypeDesc* type = FindNodeType(n.Type);
            float w = 235.0f;
            float h = 52.0f; // title + padding + Name input
            if (type != nullptr)
            {
                h += 22.0f * static_cast<float>(type->Inputs.size());
                h += 22.0f * static_cast<float>(type->Outputs.size());
                if (type->bHasClipIndex)
                {
                    h += 28.0f;
                    const float nameW = 70.0f + 7.5f * static_cast<float>(std::min<size_t>(n.ClipName.size(), 34));
                    w = std::max(w, nameW);
                }
                if (type->bHasParam) h += 26.0f;
                if (type->bHasParam2) h += 26.0f;
                if (type->bHasSlot) h += 26.0f;
                if (type->bHasSelect) h += 78.0f;
                if (type->bHasMask) h += 52.0f;
                if (type->bHasLoop) h += 26.0f;
                if (type->bHasAdditiveSpace) h += 26.0f;
                if (type->bHasIKChain) h += 78.0f;
                if (type->bHasCacheName) h += 26.0f;
            }
            return glm::vec2(w, h);
        }

        glm::vec2 NodeSizeOf(const EditorNode& n, const std::map<int, glm::vec2>* measured)
        {
            if (measured != nullptr)
            {
                if (auto it = measured->find(n.Id); it != measured->end() && it->second.x > 16.0f && it->second.y > 16.0f)
                {
                    return it->second;
                }
            }
            return EstimateAnimNodeSize(n);
        }
    } // namespace

    bool EditorGraph::HasOverlaps(const std::map<int, glm::vec2>* measuredSizes, float minGapX, float minGapY) const
    {
        for (size_t i = 0; i < Nodes.size(); ++i)
        {
            const EditorNode& a = Nodes[i];
            const glm::vec2 sa = NodeSizeOf(a, measuredSizes);
            for (size_t j = i + 1; j < Nodes.size(); ++j)
            {
                const EditorNode& b = Nodes[j];
                const glm::vec2 sb = NodeSizeOf(b, measuredSizes);
                const bool overlapX = (a.PosX < b.PosX + sb.x + minGapX) && (b.PosX < a.PosX + sa.x + minGapX);
                const bool overlapY = (a.PosY < b.PosY + sb.y + minGapY) && (b.PosY < a.PosY + sa.y + minGapY);
                if (overlapX && overlapY)
                {
                    return true;
                }
            }
        }
        return false;
    }

    void EditorGraph::AutoLayout(const std::map<int, glm::vec2>* measuredSizes, float padX, float padY)
    {
        if (Nodes.empty())
        {
            return;
        }

        std::map<int, size_t> idxById;
        std::vector<glm::vec2> sizes(Nodes.size());
        for (size_t i = 0; i < Nodes.size(); ++i)
        {
            idxById[Nodes[i].Id] = i;
            sizes[i] = NodeSizeOf(Nodes[i], measuredSizes);
        }

        // Build consumer / producer adjacency (including virtual SaveCachedPose -> UseCachedPose edges).
        std::vector<std::vector<std::pair<size_t, int>>> inputsOf(Nodes.size());   // (producerIdx, pinOrder)
        std::vector<std::vector<std::pair<size_t, int>>> outputsOf(Nodes.size());  // (consumerIdx, pinOrder)

        auto pinOrderOf = [](const EditorNode& consumer, const std::string& pinName) -> int
        {
            // Numeric suffix (e.g. Sample0..Sample16, In0..In12) preserves authored blend order cleanly.
            size_t digitPos = pinName.size();
            while (digitPos > 0 && pinName[digitPos - 1] >= '0' && pinName[digitPos - 1] <= '9')
            {
                --digitPos;
            }
            if (digitPos < pinName.size())
            {
                return std::atoi(pinName.c_str() + digitPos);
            }
            if (const NodeTypeDesc* type = FindNodeType(consumer.Type))
            {
                for (size_t k = 0; k < type->Inputs.size(); ++k)
                {
                    if (type->Inputs[k].Name == pinName) return static_cast<int>(k);
                }
            }
            return 0;
        };

        for (const EditorLink& l : Links)
        {
            const auto itFrom = idxById.find(l.FromNode);
            const auto itTo = idxById.find(l.ToNode);
            if (itFrom == idxById.end() || itTo == idxById.end()) continue;
            const int po = pinOrderOf(Nodes[itTo->second], l.ToPin);
            inputsOf[itTo->second].push_back({itFrom->second, po});
            outputsOf[itFrom->second].push_back({itTo->second, po});
        }
        for (size_t i = 0; i < Nodes.size(); ++i)
        {
            if (Nodes[i].Type == "UseCachedPose" && !Nodes[i].CacheName.empty())
            {
                for (size_t j = 0; j < Nodes.size(); ++j)
                {
                    if (Nodes[j].Type == "SaveCachedPose" && Nodes[j].CacheName == Nodes[i].CacheName)
                    {
                        inputsOf[i].push_back({j, 0});
                        outputsOf[j].push_back({i, 0});
                    }
                }
            }
        }

        // Longest path to sinks (Root sits at distToSink = 0 -> rightmost column, ALAP right-aligned).
        std::vector<int> distToSink(Nodes.size(), -1);
        std::vector<bool> visiting(Nodes.size(), false);
        std::function<int(size_t)> computeDist = [&](size_t u) -> int
        {
            if (distToSink[u] >= 0) return distToSink[u];
            if (visiting[u]) return 0; // cycle guard
            visiting[u] = true;
            int best = 0;
            for (const auto& [v, _] : outputsOf[u])
            {
                best = std::max(best, 1 + computeDist(v));
            }
            visiting[u] = false;
            distToSink[u] = best;
            return best;
        };

        int maxDist = 0;
        for (size_t i = 0; i < Nodes.size(); ++i)
        {
            maxDist = std::max(maxDist, computeDist(i));
        }

        const int numCols = maxDist + 1;
        std::vector<std::vector<size_t>> cols(static_cast<size_t>(numCols));
        std::vector<int> colOf(Nodes.size(), 0);
        for (size_t i = 0; i < Nodes.size(); ++i)
        {
            const int c = maxDist - distToSink[i];
            colOf[i] = c;
            cols[static_cast<size_t>(c)].push_back(i);
        }

        // Order each column from right -> left by normalized nearest-column consumer rank & input pin order.
        std::vector<float> normOrder(Nodes.size(), 0.5f);
        std::vector<float> orderKey(Nodes.size(), 0.0f);
        for (int c = numCols - 1; c >= 0; --c)
        {
            auto& col = cols[static_cast<size_t>(c)];
            for (size_t idx : col)
            {
                if (outputsOf[idx].empty())
                {
                    orderKey[idx] = static_cast<float>(idx);
                }
                else
                {
                    int minConsCol = std::numeric_limits<int>::max();
                    for (const auto& [v, _] : outputsOf[idx])
                    {
                        minConsCol = std::min(minConsCol, colOf[v]);
                    }
                    float sum = 0.0f;
                    int count = 0;
                    for (const auto& [v, pinOrd] : outputsOf[idx])
                    {
                        if (colOf[v] != minConsCol) continue;
                        sum += normOrder[v] * 1000.0f + static_cast<float>(pinOrd);
                        ++count;
                    }
                    orderKey[idx] = (count > 0) ? (sum / static_cast<float>(count)) : static_cast<float>(idx);
                }
            }
            std::stable_sort(col.begin(), col.end(), [&](size_t a, size_t b)
                             {
                                 if (std::fabs(orderKey[a] - orderKey[b]) > 1e-4f)
                                     return orderKey[a] < orderKey[b];
                                 return a < b;
                             });
            const float denom = col.size() > 1 ? static_cast<float>(col.size() - 1) : 1.0f;
            for (size_t r = 0; r < col.size(); ++r)
            {
                normOrder[col[r]] = col.size() > 1 ? (static_cast<float>(r) / denom) : 0.5f;
            }
        }

        // Compute non-overlapping column X positions from maximum rendered width of each column.
        std::vector<float> colX(static_cast<size_t>(numCols), 40.0f);
        for (int c = 1; c < numCols; ++c)
        {
            float maxW = 220.0f;
            for (size_t idx : cols[static_cast<size_t>(c - 1)])
            {
                maxW = std::max(maxW, sizes[idx].x);
            }
            colX[static_cast<size_t>(c)] = colX[static_cast<size_t>(c - 1)] + maxW + padX;
        }

        // Tag nodes connected to the leftmost column (main spine) vs auxiliary mid-spine short branches.
        std::vector<bool> onMainSpine(Nodes.size(), false);
        for (int c = 0; c < numCols; ++c)
        {
            for (size_t u : cols[static_cast<size_t>(c)])
            {
                if (c == 0)
                {
                    onMainSpine[u] = true;
                }
                else
                {
                    for (const auto& [p, _] : inputsOf[u])
                    {
                        if (onMainSpine[p])
                        {
                            onMainSpine[u] = true;
                            break;
                        }
                    }
                }
            }
        }

        // Pass 1 (left -> right): lay out main spine smoothly centered on spine inputs, keeping zero overlap.
        std::vector<float> posY(Nodes.size(), 40.0f);
        for (int c = 0; c < numCols; ++c)
        {
            auto& col = cols[static_cast<size_t>(c)];
            if (col.empty()) continue;

            std::vector<float> desiredY(col.size(), 40.0f);
            for (size_t r = 0; r < col.size(); ++r)
            {
                const size_t u = col[r];
                float minCY = std::numeric_limits<float>::max();
                float maxCY = -std::numeric_limits<float>::max();
                bool usedSpineInput = false;
                for (const auto& [p, _] : inputsOf[u])
                {
                    if (onMainSpine[u] && !onMainSpine[p]) continue;
                    const float cy = posY[p] + 0.5f * sizes[p].y;
                    minCY = std::min(minCY, cy);
                    maxCY = std::max(maxCY, cy);
                    usedSpineInput = true;
                }
                if (!usedSpineInput && !inputsOf[u].empty())
                {
                    for (const auto& [p, _] : inputsOf[u])
                    {
                        const float cy = posY[p] + 0.5f * sizes[p].y;
                        minCY = std::min(minCY, cy);
                        maxCY = std::max(maxCY, cy);
                    }
                    usedSpineInput = true;
                }
                if (usedSpineInput)
                {
                    desiredY[r] = 0.5f * (minCY + maxCY) - 0.5f * sizes[u].y;
                }
                else
                {
                    desiredY[r] = (r == 0) ? 40.0f : (desiredY[r - 1] + sizes[col[r - 1]].y + padY);
                }
            }

            for (size_t r = 0; r < col.size(); ++r)
            {
                float y = std::max(40.0f, desiredY[r]);
                if (r > 0)
                {
                    const float minY = posY[col[r - 1]] + sizes[col[r - 1]].y + padY;
                    if (y < minY) y = minY;
                }
                posY[col[r]] = y;
            }
        }

        // Pass 2 (right -> left): tuck mid-spine short branches (!onMainSpine) neatly beside their downstream
        // consumers instead of leaving them stranded at y = 40 far above the main spine, while strictly keeping
        // zero vertical overlap inside every column.
        for (int c = numCols - 2; c >= 1; --c)
        {
            auto& col = cols[static_cast<size_t>(c)];
            bool hasSideBranch = false;
            for (size_t u : col)
            {
                if (!onMainSpine[u] && !outputsOf[u].empty())
                {
                    hasSideBranch = true;
                    break;
                }
            }
            if (!hasSideBranch) continue;

            std::vector<std::pair<float, size_t>> ordered;
            ordered.reserve(col.size());
            for (size_t u : col)
            {
                float targetY = posY[u];
                if (!onMainSpine[u] && !outputsOf[u].empty())
                {
                    float sumCY = 0.0f;
                    for (const auto& [v, _] : outputsOf[u])
                    {
                        sumCY += posY[v] + 0.5f * sizes[v].y;
                    }
                    // Prefer placing auxiliary layer/clip branches just below the main spine node at the same Y.
                    targetY = (sumCY / static_cast<float>(outputsOf[u].size())) - 0.5f * sizes[u].y + 1.0f;
                }
                ordered.push_back({targetY, u});
            }
            std::stable_sort(ordered.begin(), ordered.end(), [&](const auto& a, const auto& b) -> bool
                             {
                                 if (std::fabs(a.first - b.first) > 1e-3f) return a.first < b.first;
                                 // Keep main spine node above side branch when targeting the same Y.
                                 if (onMainSpine[a.second] != onMainSpine[b.second]) return static_cast<bool>(onMainSpine[a.second]);
                                 return a.second < b.second;
                             });
            for (size_t r = 0; r < ordered.size(); ++r)
            {
                const size_t u = ordered[r].second;
                float y = std::max(40.0f, ordered[r].first);
                if (r > 0)
                {
                    const size_t prev = ordered[r - 1].second;
                    const float minY = posY[prev] + sizes[prev].y + padY;
                    if (y < minY) y = minY;
                }
                posY[u] = y;
            }
        }

        // Write back clean coordinates.
        for (size_t i = 0; i < Nodes.size(); ++i)
        {
            Nodes[i].PosX = colX[static_cast<size_t>(colOf[i])];
            Nodes[i].PosY = posY[i];
        }
    }
} // namespace RAnimation
