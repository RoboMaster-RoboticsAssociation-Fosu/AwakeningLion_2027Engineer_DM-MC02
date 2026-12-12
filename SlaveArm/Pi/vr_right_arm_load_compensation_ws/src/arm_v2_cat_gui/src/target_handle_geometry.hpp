#pragma once

#include <array>
#include <cmath>
#include <utility>
#include <visualization_msgs/msg/interactive_marker_control.hpp>
#include <visualization_msgs/msg/marker.hpp>

namespace arm_v2_cat
{
/** One pickable triangle batch per existing axis control, expressed in its local X basis. */
inline visualization_msgs::msg::Marker make_target_handle(
    const visualization_msgs::msg::InteractiveMarkerControl & control, std::size_t axis, double scale)
{
    using Point = geometry_msgs::msg::Point;
    using Marker = visualization_msgs::msg::Marker;
    using Control = visualization_msgs::msg::InteractiveMarkerControl;
    Marker shape;
    shape.type = Marker::TRIANGLE_LIST;
    shape.pose.orientation = control.orientation;
    shape.scale.x = shape.scale.y = shape.scale.z = scale;
    shape.color.r = axis == 0 ? 1.0f : 0.2f;
    shape.color.g = axis == 1 ? 1.0f : 0.2f;
    shape.color.b = axis == 2 ? 1.0f : 0.2f;
    shape.color.a = 1.0f;
    const auto triangle = [&](Point first, Point second, Point third, bool reverse = false) {
        if (reverse) { std::swap(second, third); }
        shape.points.insert(shape.points.end(), {first, second, third});
    };

    if (control.interaction_mode == Control::ROTATE_AXIS) {
        constexpr std::size_t sectors = 24;
        const double step = 2.0 * std::acos(-1.0) / sectors;
        shape.points.reserve(sectors * 6);
        const auto circle = [step](std::size_t sector, double radius) {
            Point point;
            point.y = std::cos(sector * step) * radius;
            point.z = std::sin(sector * step) * radius;
            return point;
        };
        for (std::size_t sector = 0; sector < sectors; ++sector) {
            const auto following = (sector + 1) % sectors;
            const auto inner = circle(sector, 0.48);
            const auto outer = circle(sector, 0.62);
            const auto next_inner = circle(following, 0.48);
            const auto next_outer = circle(following, 0.62);
            triangle(inner, outer, next_outer);
            triangle(inner, next_outer, next_inner);
        }
    } else {
        // Both drag directions share one mesh with solid shafts and broad tips.
        constexpr std::array<std::array<double, 2>, 4> corners{{{-1, -1}, {1, -1}, {1, 1}, {-1, 1}}};
        shape.points.reserve(120);
        for (const double direction : {1.0, -1.0}) {
            const auto section = [direction, &corners](std::size_t corner, double distance, double radius) {
                Point point;
                point.x = direction * distance;
                point.y = corners[corner][0] * radius;
                point.z = corners[corner][1] * radius;
                return point;
            };
            const bool reverse = direction < 0.0;
            const auto foot = section(0, 0.65, 0.0);
            const auto head = section(0, 0.84, 0.0);
            const auto tip = section(0, 1.0, 0.0);
            for (std::size_t corner = 0; corner < corners.size(); ++corner) {
                const auto following = (corner + 1) % corners.size();
                const auto base = section(corner, 0.65, 0.075);
                const auto next_base = section(following, 0.65, 0.075);
                const auto shoulder = section(corner, 0.84, 0.075);
                const auto next_shoulder = section(following, 0.84, 0.075);
                const auto wing = section(corner, 0.84, 0.13);
                const auto next_wing = section(following, 0.84, 0.13);
                triangle(base, next_base, next_shoulder, reverse);
                triangle(base, next_shoulder, shoulder, reverse);
                triangle(foot, next_base, base, reverse);
                triangle(head, next_wing, wing, reverse);
                triangle(wing, next_wing, tip, reverse);
            }
        }
    }
    // Face colors keep the opaque axis handles legible from either side under RViz lighting.
    shape.colors.assign(shape.points.size() / 3, shape.color);
    return shape;
}
}
