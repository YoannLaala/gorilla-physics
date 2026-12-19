#include "physics_world.hpp"

#include <cmath>
#include <string_view>

int main(int argc, char** argv)
{
    using namespace Gorilla::Physics;
    if (argc != 2 || std::string_view(argv[1]) != "falling-body")
        return 1;

    PhysicsWorld world;
    const auto floor = world.add_box({0, -0.5f, 0}, {5, 0.5f, 5}, false);
    const auto box = world.add_box({0, 4, 0}, {0.5f, 0.5f, 0.5f}, true);
    if (floor == invalid_body || box == invalid_body || world.step(-1))
        return 1;

    for (int frame = 0; frame < 180; ++frame)
    {
        if (!world.step(1.0f / 60.0f))
            return 1;
    }

    const float height = world.position(box)[1];
    world.remove(box);
    return std::abs(height - 0.5f) < 0.05f ? 0 : 1;
}
