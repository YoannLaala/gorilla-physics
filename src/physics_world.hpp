#pragma once

#include <array>
#include <cstdint>
#include <memory>

namespace Gorilla::Physics
{
    using Vector = std::array<float, 3>;
    using BodyId = uint32_t;
    inline constexpr BodyId invalid_body = 0xffffffffu;

    class PhysicsWorld
    {
    public:
        explicit PhysicsWorld(uint32_t capacity = 1024, uint32_t workers = 1);
        ~PhysicsWorld();
        PhysicsWorld(const PhysicsWorld&) = delete;
        PhysicsWorld& operator=(const PhysicsWorld&) = delete;

        BodyId add_box(const Vector& center, const Vector& half_extent, bool dynamic);
        void remove(BodyId body);
        Vector position(BodyId body) const;
        bool step(float seconds);

    private:
        struct State;
        std::unique_ptr<State> m_state;
    };
}
