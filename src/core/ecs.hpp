#ifndef ECS_HPP
#define ECS_HPP

#include <cstdint>
#include <cstddef>
#include <vector>
#include <memory>
#include <typeindex>
#include <unordered_map>
#include <algorithm>
#include <cassert>
#include "maths.hpp"

namespace ECS {

// ============================================================================
// Generational EntityID (32-bit index | 32-bit generation)
// ============================================================================
struct EntityID {
    std::uint32_t index = 0;
    std::uint32_t generation = 0;

    static constexpr EntityID null() noexcept {
        return EntityID{0xFFFFFFFFu, 0u};
    }

    constexpr bool isNull() const noexcept {
        return index == 0xFFFFFFFFu;
    }

    constexpr std::uint64_t raw() const noexcept {
        return (static_cast<std::uint64_t>(generation) << 32) | static_cast<std::uint64_t>(index);
    }

    constexpr bool operator==(const EntityID& other) const noexcept {
        return index == other.index && generation == other.generation;
    }

    constexpr bool operator!=(const EntityID& other) const noexcept {
        return !(*this == other);
    }
};

// ============================================================================
// Type-Erased Pool Interface
// ============================================================================
class IPool {
public:
    virtual ~IPool() = default;
    virtual void remove(std::uint32_t entityIndex) = 0;
    virtual bool has(std::uint32_t entityIndex) const = 0;
    virtual std::size_t size() const = 0;
    virtual void clear() = 0;
};

// ============================================================================
// Cache-Friendly Sparse-Set Component Pool<T>
// ============================================================================
template <typename T>
class ComponentPool final : public IPool {
private:
    static constexpr std::uint32_t INVALID_INDEX = 0xFFFFFFFFu;

    std::vector<std::uint32_t> sparse;   // entityIndex -> denseIndex
    std::vector<std::uint32_t> denseIds; // denseIndex  -> entityIndex
    std::vector<T> denseData;            // denseIndex  -> component payload

    void ensureSparseSize(std::uint32_t entityIndex) {
        if (entityIndex >= sparse.size()) {
            sparse.resize(static_cast<std::size_t>(entityIndex) + 1u, INVALID_INDEX);
        }
    }

public:
    bool has(std::uint32_t entityIndex) const override {
        return entityIndex < sparse.size() && sparse[entityIndex] != INVALID_INDEX;
    }

    std::size_t size() const override {
        return denseData.size();
    }

    void clear() override {
        sparse.clear();
        denseIds.clear();
        denseData.clear();
    }

    template <typename... Args>
    T& emplace(std::uint32_t entityIndex, Args&&... args) {
        ensureSparseSize(entityIndex);

        if (sparse[entityIndex] != INVALID_INDEX) {
            T& existing = denseData[sparse[entityIndex]];
            existing = T{std::forward<Args>(args)...};
            return existing;
        }

        const std::uint32_t denseIdx = static_cast<std::uint32_t>(denseData.size());
        sparse[entityIndex] = denseIdx;
        denseIds.push_back(entityIndex);
        denseData.emplace_back(std::forward<Args>(args)...);
        return denseData.back();
    }

    void remove(std::uint32_t entityIndex) override {
        if (!has(entityIndex)) return;

        const std::uint32_t denseIdx = sparse[entityIndex];
        const std::uint32_t lastDenseIdx = static_cast<std::uint32_t>(denseData.size() - 1u);
        const std::uint32_t lastEntityIdx = denseIds[lastDenseIdx];

        if (denseIdx != lastDenseIdx) {
            denseData[denseIdx] = std::move(denseData[lastDenseIdx]);
            denseIds[denseIdx] = lastEntityIdx;
            sparse[lastEntityIdx] = denseIdx;
        }

        denseData.pop_back();
        denseIds.pop_back();
        sparse[entityIndex] = INVALID_INDEX;
    }

    T& get(std::uint32_t entityIndex) {
        assert(has(entityIndex) && "Entity does not own requested component");
        return denseData[sparse[entityIndex]];
    }

    const T& get(std::uint32_t entityIndex) const {
        assert(has(entityIndex) && "Entity does not own requested component");
        return denseData[sparse[entityIndex]];
    }

    const std::vector<std::uint32_t>& entities() const noexcept { return denseIds; }
    std::vector<T>& data() noexcept { return denseData; }
    const std::vector<T>& data() const noexcept { return denseData; }
};

// ============================================================================
// ECS Registry
// ============================================================================
class Registry {
private:
    std::vector<std::uint32_t> generations;
    std::vector<std::uint8_t> aliveFlags;
    std::vector<std::uint32_t> freeIndices;
    std::size_t liveEntityCount = 0;

    std::unordered_map<std::type_index, std::unique_ptr<IPool>> pools;

    template <typename T>
    ComponentPool<T>& getOrCreatePool() {
        const std::type_index key(typeid(T));
        auto it = pools.find(key);
        if (it == pools.end()) {
            auto pool = std::make_unique<ComponentPool<T>>();
            ComponentPool<T>* rawPtr = pool.get();
            pools.emplace(key, std::move(pool));
            return *rawPtr;
        }
        return *static_cast<ComponentPool<T>*>(it->second.get());
    }

    template <typename T>
    ComponentPool<T>* findPool() {
        const std::type_index key(typeid(T));
        auto it = pools.find(key);
        return (it != pools.end()) ? static_cast<ComponentPool<T>*>(it->second.get()) : nullptr;
    }

    template <typename T>
    const ComponentPool<T>* findPool() const {
        const std::type_index key(typeid(T));
        auto it = pools.find(key);
        return (it != pools.end()) ? static_cast<const ComponentPool<T>*>(it->second.get()) : nullptr;
    }

public:
    EntityID create() {
        std::uint32_t idx = 0;
        if (!freeIndices.empty()) {
            idx = freeIndices.back();
            freeIndices.pop_back();
            aliveFlags[idx] = 1u;
        } else {
            idx = static_cast<std::uint32_t>(generations.size());
            generations.push_back(1u); // Start at generation 1 so {0, 0} is never confused with valid
            aliveFlags.push_back(1u);
        }
        ++liveEntityCount;
        return EntityID{idx, generations[idx]};
    }

    bool isAlive(EntityID e) const noexcept {
        return !e.isNull() &&
               e.index < generations.size() &&
               aliveFlags[e.index] != 0u &&
               generations[e.index] == e.generation;
    }

    void destroy(EntityID e) {
        if (!isAlive(e)) return;

        for (auto& kv : pools) {
            kv.second->remove(e.index);
        }

        aliveFlags[e.index] = 0u;
        ++generations[e.index];
        freeIndices.push_back(e.index);
        --liveEntityCount;
    }

    std::size_t aliveCount() const noexcept {
        return liveEntityCount;
    }

    void clear() {
        for (auto& kv : pools) {
            kv.second->clear();
        }
        generations.clear();
        aliveFlags.clear();
        freeIndices.clear();
        liveEntityCount = 0;
    }

    template <typename T, typename... Args>
    T& add(EntityID e, Args&&... args) {
        assert(isAlive(e) && "Cannot add component to dead or stale EntityID");
        return getOrCreatePool<T>().emplace(e.index, std::forward<Args>(args)...);
    }

    template <typename T>
    void remove(EntityID e) {
        if (!isAlive(e)) return;
        if (auto* pool = findPool<T>()) {
            pool->remove(e.index);
        }
    }

    template <typename T>
    bool has(EntityID e) const {
        if (!isAlive(e)) return false;
        const auto* pool = findPool<T>();
        return pool != nullptr && pool->has(e.index);
    }

    template <typename T>
    T& get(EntityID e) {
        assert(isAlive(e) && "Cannot get component from dead or stale EntityID");
        auto* pool = findPool<T>();
        assert(pool != nullptr && "Component pool does not exist");
        return pool->get(e.index);
    }

    template <typename T>
    const T& get(EntityID e) const {
        assert(isAlive(e) && "Cannot get component from dead or stale EntityID");
        const auto* pool = findPool<T>();
        assert(pool != nullptr && "Component pool does not exist");
        return pool->get(e.index);
    }

    template <typename T>
    std::size_t count() const {
        const auto* pool = findPool<T>();
        return pool ? pool->size() : 0u;
    }

    // Iterate over all entities possessing First and Rest... components
    template <typename First, typename... Rest, typename Func>
    void each(Func&& fn) {
        auto* firstPool = findPool<First>();
        if (!firstPool || firstPool->size() == 0u) return;

        // Fetch remaining pools once up front; abort early if any required pool is empty
        auto restPools = std::make_tuple(findPool<Rest>()...);
        bool allExist = ((std::get<ComponentPool<Rest>*>(restPools) != nullptr) && ...);
        if (!allExist) return;

        // Iterate over denseIds of First (iterate backward-safe if callback doesn't destroy First,
        // or snapshot-free forward pass for standard frame updates)
        const auto& ids = firstPool->entities();
        auto& firstData = firstPool->data();

        for (std::size_t i = 0; i < ids.size(); ++i) {
            const std::uint32_t entityIdx = ids[i];
            if (aliveFlags[entityIdx] == 0u) continue;

            if ((std::get<ComponentPool<Rest>*>(restPools)->has(entityIdx) && ...)) {
                EntityID eid{entityIdx, generations[entityIdx]};
                fn(eid, firstData[i], std::get<ComponentPool<Rest>*>(restPools)->get(entityIdx)...);
            }
        }
    }
};

// ============================================================================
// Core Engine & RPG Components
// ============================================================================
struct Transform {
    PhysMath::Vec3 position{0.0f, 0.0f, 0.0f};
    PhysMath::Quat orientation{1.0f, 0.0f, 0.0f, 0.0f};
    PhysMath::Vec3 scale{1.0f, 1.0f, 1.0f};
};

struct RigidBodyRef {
    int bodyIndex = -1;
};

struct ControllerRef {
    int controllerIndex = -1;
};

struct Health {
    float current = 100.0f;
    float max = 100.0f;
    float invulnTimer = 0.0f;

    bool isDead() const noexcept { return current <= 0.0f; }
};

struct CombatStats {
    float attackDamage = 25.0f;
    float knockbackImpulse = 6.0f;
    float attackRange = 1.6f;
    float attackCooldown = 0.75f;
    float cooldownTimer = 0.0f;
};

struct AIChase {
    EntityID target = EntityID::null();
    float aggroRange = 10.0f;
    float stopDistance = 1.35f;
    float moveSpeed = 3.5f;
};

} // namespace ECS

#endif // ECS_HPP