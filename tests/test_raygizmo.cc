#include <doctest/doctest.h>
#include <raygizmo.h>

#include <limits>

namespace {

int pickingByteOffset(int x, int y) { return 4 * (y * RGIZMO_PICKING_FBO_WIDTH + x); }

constexpr int kMaxPickingOffset = 4 * (RGIZMO_PICKING_FBO_WIDTH * RGIZMO_PICKING_FBO_HEIGHT - 1);

}  // namespace

TEST_CASE("Picking coordinates clamp exact viewport edges within FBO bounds") {
    const Rectangle viewport{10.0f, 20.0f, 800.0f, 600.0f};
    int x = -1;
    int y = -1;

    SUBCASE("Top-left corner (0, 0) maps to (0, 511)") {
        rgizmo_get_picking_coords({0.0f, 0.0f}, viewport, RGIZMO_PICKING_FBO_WIDTH,
                                  RGIZMO_PICKING_FBO_HEIGHT, &x, &y);
        CHECK(x == 0);
        CHECK(y == RGIZMO_PICKING_FBO_HEIGHT - 1);
        int idx = pickingByteOffset(x, y);
        CHECK(idx >= 0);
        CHECK(idx <= kMaxPickingOffset);
    }

    SUBCASE("Top-right corner (width, 0) clamps to (511, 511), not 512") {
        rgizmo_get_picking_coords({viewport.width, 0.0f}, viewport, RGIZMO_PICKING_FBO_WIDTH,
                                  RGIZMO_PICKING_FBO_HEIGHT, &x, &y);
        CHECK(x == RGIZMO_PICKING_FBO_WIDTH - 1);
        CHECK(y == RGIZMO_PICKING_FBO_HEIGHT - 1);
        int idx = pickingByteOffset(x, y);
        CHECK(idx >= 0);
        CHECK(idx <= kMaxPickingOffset);
    }

    SUBCASE("Bottom-left corner (0, height) maps to (0, 0)") {
        rgizmo_get_picking_coords({0.0f, viewport.height}, viewport, RGIZMO_PICKING_FBO_WIDTH,
                                  RGIZMO_PICKING_FBO_HEIGHT, &x, &y);
        CHECK(x == 0);
        CHECK(y == 0);
        int idx = pickingByteOffset(x, y);
        CHECK(idx >= 0);
        CHECK(idx <= kMaxPickingOffset);
    }

    SUBCASE("Bottom-right corner (width, height) clamps to (511, 0)") {
        rgizmo_get_picking_coords({viewport.width, viewport.height}, viewport,
                                  RGIZMO_PICKING_FBO_WIDTH, RGIZMO_PICKING_FBO_HEIGHT, &x, &y);
        CHECK(x == RGIZMO_PICKING_FBO_WIDTH - 1);
        CHECK(y == 0);
        int idx = pickingByteOffset(x, y);
        CHECK(idx >= 0);
        CHECK(idx <= kMaxPickingOffset);
    }

    SUBCASE("Midpoint edges stay within bounds") {
        const Vector2 edges[] = {
            {viewport.width * 0.5f, 0.0f},
            {viewport.width * 0.5f, viewport.height},
            {0.0f, viewport.height * 0.5f},
            {viewport.width, viewport.height * 0.5f},
        };
        for (const Vector2& pt : edges) {
            rgizmo_get_picking_coords(pt, viewport, RGIZMO_PICKING_FBO_WIDTH,
                                      RGIZMO_PICKING_FBO_HEIGHT, &x, &y);
            CHECK(x >= 0);
            CHECK(x <= RGIZMO_PICKING_FBO_WIDTH - 1);
            CHECK(y >= 0);
            CHECK(y <= RGIZMO_PICKING_FBO_HEIGHT - 1);
            int idx = pickingByteOffset(x, y);
            CHECK(idx >= 0);
            CHECK(idx <= kMaxPickingOffset);
        }
    }
}

TEST_CASE("Picking coordinates clamp out-of-bounds negative and positive mouse coordinates") {
    const Rectangle viewport{0.0f, 0.0f, 800.0f, 600.0f};
    int x = -1;
    int y = -1;

    rgizmo_get_picking_coords({-50.0f, -50.0f}, viewport, RGIZMO_PICKING_FBO_WIDTH,
                              RGIZMO_PICKING_FBO_HEIGHT, &x, &y);
    CHECK(x == 0);
    CHECK(y == RGIZMO_PICKING_FBO_HEIGHT - 1);
    CHECK(pickingByteOffset(x, y) >= 0);
    CHECK(pickingByteOffset(x, y) <= kMaxPickingOffset);

    rgizmo_get_picking_coords({2000.0f, 2000.0f}, viewport, RGIZMO_PICKING_FBO_WIDTH,
                              RGIZMO_PICKING_FBO_HEIGHT, &x, &y);
    CHECK(x == RGIZMO_PICKING_FBO_WIDTH - 1);
    CHECK(y == 0);
    CHECK(pickingByteOffset(x, y) >= 0);
    CHECK(pickingByteOffset(x, y) <= kMaxPickingOffset);

    rgizmo_get_picking_coords({2000.0f, -50.0f}, viewport, RGIZMO_PICKING_FBO_WIDTH,
                              RGIZMO_PICKING_FBO_HEIGHT, &x, &y);
    CHECK(x == RGIZMO_PICKING_FBO_WIDTH - 1);
    CHECK(y == RGIZMO_PICKING_FBO_HEIGHT - 1);
    CHECK(pickingByteOffset(x, y) >= 0);
    CHECK(pickingByteOffset(x, y) <= kMaxPickingOffset);

    rgizmo_get_picking_coords({-50.0f, 2000.0f}, viewport, RGIZMO_PICKING_FBO_WIDTH,
                              RGIZMO_PICKING_FBO_HEIGHT, &x, &y);
    CHECK(x == 0);
    CHECK(y == 0);
    CHECK(pickingByteOffset(x, y) >= 0);
    CHECK(pickingByteOffset(x, y) <= kMaxPickingOffset);
}

TEST_CASE("Picking coordinates guard invalid dimensions, NaN/Inf, and null output pointers") {
    int x = 99;
    int y = 99;

    SUBCASE("Null output pointers do not crash") {
        rgizmo_get_picking_coords({10.0f, 10.0f}, {0.0f, 0.0f, 100.0f, 100.0f},
                                  RGIZMO_PICKING_FBO_WIDTH, RGIZMO_PICKING_FBO_HEIGHT, nullptr, &y);
        CHECK(y == 99);
        rgizmo_get_picking_coords({10.0f, 10.0f}, {0.0f, 0.0f, 100.0f, 100.0f},
                                  RGIZMO_PICKING_FBO_WIDTH, RGIZMO_PICKING_FBO_HEIGHT, &x, nullptr);
        CHECK(x == 99);
    }

    SUBCASE("Zero or negative viewport dimensions return (0, 0)") {
        rgizmo_get_picking_coords({10.0f, 10.0f}, {0.0f, 0.0f, 0.0f, 100.0f},
                                  RGIZMO_PICKING_FBO_WIDTH, RGIZMO_PICKING_FBO_HEIGHT, &x, &y);
        CHECK(x == 0);
        CHECK(y == 0);

        x = 99;
        y = 99;
        rgizmo_get_picking_coords({10.0f, 10.0f}, {0.0f, 0.0f, 100.0f, -5.0f},
                                  RGIZMO_PICKING_FBO_WIDTH, RGIZMO_PICKING_FBO_HEIGHT, &x, &y);
        CHECK(x == 0);
        CHECK(y == 0);
    }

    SUBCASE("Zero or negative FBO dimensions return (0, 0)") {
        rgizmo_get_picking_coords({10.0f, 10.0f}, {0.0f, 0.0f, 100.0f, 100.0f}, 0,
                                  RGIZMO_PICKING_FBO_HEIGHT, &x, &y);
        CHECK(x == 0);
        CHECK(y == 0);

        x = 99;
        y = 99;
        rgizmo_get_picking_coords({10.0f, 10.0f}, {0.0f, 0.0f, 100.0f, 100.0f},
                                  RGIZMO_PICKING_FBO_WIDTH, -1, &x, &y);
        CHECK(x == 0);
        CHECK(y == 0);
    }

    SUBCASE("NaN and Inf inputs return (0, 0)") {
        const float nan_val = std::numeric_limits<float>::quiet_NaN();
        const float inf_val = std::numeric_limits<float>::infinity();

        rgizmo_get_picking_coords({nan_val, 10.0f}, {0.0f, 0.0f, 100.0f, 100.0f},
                                  RGIZMO_PICKING_FBO_WIDTH, RGIZMO_PICKING_FBO_HEIGHT, &x, &y);
        CHECK(x == 0);
        CHECK(y == 0);

        x = 99;
        y = 99;
        rgizmo_get_picking_coords({10.0f, inf_val}, {0.0f, 0.0f, 100.0f, 100.0f},
                                  RGIZMO_PICKING_FBO_WIDTH, RGIZMO_PICKING_FBO_HEIGHT, &x, &y);
        CHECK(x == 0);
        CHECK(y == 0);

        x = 99;
        y = 99;
        rgizmo_get_picking_coords({10.0f, 10.0f}, {0.0f, 0.0f, inf_val, 100.0f},
                                  RGIZMO_PICKING_FBO_WIDTH, RGIZMO_PICKING_FBO_HEIGHT, &x, &y);
        CHECK(x == 0);
        CHECK(y == 0);

        x = 99;
        y = 99;
        rgizmo_get_picking_coords({10.0f, 10.0f}, {0.0f, 0.0f, 100.0f, nan_val},
                                  RGIZMO_PICKING_FBO_WIDTH, RGIZMO_PICKING_FBO_HEIGHT, &x, &y);
        CHECK(x == 0);
        CHECK(y == 0);
    }
}
