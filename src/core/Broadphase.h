#pragma once
#include <vector>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <cmath>
#include <cstdint>
#include "rigidbody.h"

class SpatialHashGrid {
private:
    float cellSize;
    float invCellSize;

    struct CellCoord {
        int x, y, z;
        bool operator==(const CellCoord& o) const {
            return x == o.x && y == o.y && z == o.z;
        }
    };

    struct CellHash {
        std::size_t operator()(const CellCoord& c) const noexcept {
            const std::size_t h1 = static_cast<std::size_t>(c.x) * 73856093u;
            const std::size_t h2 = static_cast<std::size_t>(c.y) * 19349663u;
            const std::size_t h3 = static_cast<std::size_t>(c.z) * 83492791u;
            return h1 ^ h2 ^ h3;
        }
    };

    std::unordered_map<CellCoord, std::vector<int>, CellHash> cells;
    std::vector<AABB> cachedAABBs;

public:
    explicit SpatialHashGrid(float cellSize = 2.0f)
        : cellSize(cellSize), invCellSize(1.0f / cellSize) {}

    void computeCandidatePairs(const std::vector<RigidBody>& bodies,
                               std::vector<std::pair<int, int>>& outPairs) {
        outPairs.clear();
        cells.clear();

        const int n = static_cast<int>(bodies.size());
        cachedAABBs.resize(n);

        for (int i = 0; i < n; ++i) {
            cachedAABBs[i] = bodies[i].getWorldAABB();
            const AABB& box = cachedAABBs[i];

            int minX = static_cast<int>(std::floor(box.min.x * invCellSize));
            int minY = static_cast<int>(std::floor(box.min.y * invCellSize));
            int minZ = static_cast<int>(std::floor(box.min.z * invCellSize));

            int maxX = static_cast<int>(std::floor(box.max.x * invCellSize));
            int maxY = static_cast<int>(std::floor(box.max.y * invCellSize));
            int maxZ = static_cast<int>(std::floor(box.max.z * invCellSize));

            for (int x = minX; x <= maxX; ++x) {
                for (int y = minY; y <= maxY; ++y) {
                    for (int z = minZ; z <= maxZ; ++z) {
                        cells[{x, y, z}].push_back(i);
                    }
                }
            }
        }

        std::unordered_set<std::uint64_t> seenPairs;
        seenPairs.reserve(static_cast<std::size_t>(n) * 4);

        for (const auto& entry : cells) {
            const auto& bucket = entry.second;
            const std::size_t count = bucket.size();
            for (std::size_t a = 0; a < count; ++a) {
                for (std::size_t b = a + 1; b < count; ++b) {
                    int idxA = bucket[a];
                    int idxB = bucket[b];
                    if (idxA == idxB) continue;
                    if (idxA > idxB) std::swap(idxA, idxB);

                    if (bodies[idxA].invMass <= 0.0f && bodies[idxB].invMass <= 0.0f) continue;

                    std::uint64_t key = (static_cast<std::uint64_t>(static_cast<std::uint32_t>(idxA)) << 32) |
                                         static_cast<std::uint64_t>(static_cast<std::uint32_t>(idxB));
                    if (seenPairs.insert(key).second) {
                        if (cachedAABBs[idxA].overlaps(cachedAABBs[idxB])) {
                            outPairs.emplace_back(idxA, idxB);
                        }
                    }
                }
            }
        }
    }

    const std::vector<AABB>& getCachedAABBs() const { return cachedAABBs; }
};