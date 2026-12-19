#include "physics_world.hpp"

#include <Jolt/Jolt.h>
#include <Jolt/Core/Factory.h>
#include <Jolt/Core/JobSystemThreadPool.h>
#include <Jolt/Core/TempAllocator.h>
#include <Jolt/Physics/Body/BodyCreationSettings.h>
#include <Jolt/Physics/Collision/Shape/BoxShape.h>
#include <Jolt/Physics/PhysicsSystem.h>
#include <Jolt/RegisterTypes.h>

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <unordered_set>

namespace Gorilla::Physics
{
    namespace
    {
        constexpr JPH::ObjectLayer still = 0;
        constexpr JPH::ObjectLayer moving = 1;
        constexpr JPH::BroadPhaseLayer still_broad(0);
        constexpr JPH::BroadPhaseLayer moving_broad(1);

        struct Runtime
        {
            Runtime()
            {
                JPH::RegisterDefaultAllocator();
                JPH::Factory::sInstance = &factory;
                JPH::RegisterTypes();
            }
            ~Runtime()
            {
                JPH::UnregisterTypes();
                JPH::Factory::sInstance = nullptr;
            }
            JPH::Factory factory;
        };

        class Layers final : public JPH::BroadPhaseLayerInterface
        {
        public:
            JPH::uint GetNumBroadPhaseLayers() const override { return 2; }

            JPH::BroadPhaseLayer GetBroadPhaseLayer(JPH::ObjectLayer layer) const override
            {
                return layer == moving ? moving_broad : still_broad;
            }

#if defined(JPH_EXTERNAL_PROFILE) || defined(JPH_PROFILE_ENABLED)
            const char* GetBroadPhaseLayerName(JPH::BroadPhaseLayer layer) const override
            {
                return layer == moving_broad ? "moving" : "still";
            }
#endif
        };

        class PairFilter final : public JPH::ObjectLayerPairFilter
        {
        public:
            bool ShouldCollide(JPH::ObjectLayer first, JPH::ObjectLayer second) const override
            {
                return first == moving || second == moving;
            }
        };

        class BroadPhaseFilter final : public JPH::ObjectVsBroadPhaseLayerFilter
        {
        public:
            bool ShouldCollide(JPH::ObjectLayer layer, JPH::BroadPhaseLayer broad) const override
            {
                return layer == moving || broad == moving_broad;
            }
        };
    }

    struct PhysicsWorld::State
    {
        Layers layers;
        PairFilter pairs;
        BroadPhaseFilter broad;
        JPH::TempAllocatorImplWithMallocFallback temporary{4 * 1024 * 1024};
        JPH::JobSystemThreadPool jobs;
        JPH::PhysicsSystem physics;
        std::unordered_set<BodyId> bodies;

        State(uint32_t capacity, uint32_t workers)
            : jobs(JPH::cMaxPhysicsJobs, JPH::cMaxPhysicsBarriers, static_cast<int>(workers))
        {
            physics.Init(capacity, 0, capacity * 8, capacity * 4, layers, broad, pairs);
        }
    };

    PhysicsWorld::PhysicsWorld(uint32_t capacity, uint32_t workers)
    {
        if (capacity == 0 || capacity > (1u << 19) || workers > 64)
            throw std::invalid_argument("Invalid physics world capacity or worker count");

        static const Runtime runtime;
        m_state = std::make_unique<State>(capacity, workers);
    }

    PhysicsWorld::~PhysicsWorld() = default;

    BodyId PhysicsWorld::add_box(const Vector& center, const Vector& half_extent, bool dynamic)
    {
        if (!std::all_of(center.begin(), center.end(), [](float value) { return std::isfinite(value); })
            || !std::all_of(half_extent.begin(), half_extent.end(), [](float value)
            {
                return value > 0 && std::isfinite(value);
            }))
            return invalid_body;

        const float radius = std::min(0.05f, *std::min_element(half_extent.begin(), half_extent.end()));
        const JPH::RefConst<JPH::BoxShape> shape = new JPH::BoxShape(
            JPH::Vec3(half_extent[0], half_extent[1], half_extent[2]), radius);
        const JPH::BodyCreationSettings settings(shape, JPH::RVec3(center[0], center[1], center[2]),
            JPH::Quat::sIdentity(), dynamic ? JPH::EMotionType::Dynamic : JPH::EMotionType::Static,
            dynamic ? moving : still);
        auto& bodies = m_state->physics.GetBodyInterface();
        const auto body = bodies.CreateAndAddBody(settings, dynamic ? JPH::EActivation::Activate : JPH::EActivation::DontActivate);
        if (body.IsInvalid())
            return invalid_body;

        const auto id = body.GetIndexAndSequenceNumber();
        m_state->bodies.insert(id);
        return id;
    }

    void PhysicsWorld::remove(BodyId body)
    {
        if (m_state->bodies.erase(body) != 0)
        {
            auto& bodies = m_state->physics.GetBodyInterface();
            bodies.RemoveBody(JPH::BodyID(body));
            bodies.DestroyBody(JPH::BodyID(body));
        }
    }

    Vector PhysicsWorld::position(BodyId body) const
    {
        if (!m_state->bodies.contains(body))
            throw std::out_of_range("Unknown physics body");

        const auto position = m_state->physics.GetBodyInterface().GetPosition(JPH::BodyID(body));
        return {float(position.GetX()), float(position.GetY()), float(position.GetZ())};
    }

    bool PhysicsWorld::step(float seconds)
    {
        return seconds > 0 && std::isfinite(seconds)
            && m_state->physics.Update(seconds, 1, &m_state->temporary, &m_state->jobs) == JPH::EPhysicsUpdateError::None;
    }
}
