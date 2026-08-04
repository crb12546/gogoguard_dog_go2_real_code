import math
import sys
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
PACKAGE = ROOT / "src" / "go2_site_ops"
if str(PACKAGE) not in sys.path:
    sys.path.insert(0, str(PACKAGE))

from go2_site_ops.route_contract import (  # noqa: E402
    RouteError,
    parse_route,
    route_payload,
    validate_route_forbidden_regions,
)


class RouteContractTest(unittest.TestCase):
    def test_xy_editor_points_receive_map_frame_headings(self):
        payload = route_payload("main-route", [[0, 0], [2, 0], [2, 2]])
        route = parse_route(payload)
        self.assertEqual(route.route_id, "main-route")
        self.assertAlmostEqual(route.waypoints[0].yaw, 0.0)
        self.assertAlmostEqual(route.waypoints[1].yaw, math.pi / 2.0)
        self.assertAlmostEqual(route.waypoints[2].yaw, math.pi / 2.0)
        self.assertAlmostEqual(route.length_m, 4.0)

    def test_route_cannot_cross_operator_confirmed_no_go_area(self):
        route = parse_route(route_payload("main-route", [[0, 0], [10, 0]]))
        region = {
            "taskId": "no-go-1",
            "bounds": {"min": [4.0, -1.0, 0.0], "max": [6.0, 1.0, 2.0]},
        }
        with self.assertRaisesRegex(RouteError, "no-go-1"):
            validate_route_forbidden_regions(route, [region], clearance_m=0.45)

    def test_route_beside_no_go_area_is_allowed_with_clearance(self):
        route = parse_route(route_payload("main-route", [[0, 2], [10, 2]]))
        region = {
            "taskId": "no-go-1",
            "bounds": {"min": [4.0, -1.0, 0.0], "max": [6.0, 1.0, 2.0]},
        }
        validate_route_forbidden_regions(route, [region], clearance_m=0.45)

    def test_operator_polygon_uses_its_exact_shape_not_only_bounding_box(self):
        triangle = {
            "taskId": "triangle-no-go",
            "bounds": {"min": [0.0, 0.0, 0.0], "max": [10.0, 10.0, 2.0]},
            "evidence": {
                "boundaryPolygon": [[0.0, 0.0], [10.0, 0.0], [0.0, 10.0]],
            },
        }
        outside_triangle = parse_route(
            route_payload("outside", [[8.5, 8.5], [9.5, 9.5]])
        )
        validate_route_forbidden_regions(
            outside_triangle, [triangle], clearance_m=0.1
        )

        crossing_triangle = parse_route(
            route_payload("crossing", [[-1.0, 1.0], [6.0, 1.0]])
        )
        with self.assertRaisesRegex(RouteError, "triangle-no-go"):
            validate_route_forbidden_regions(
                crossing_triangle, [triangle], clearance_m=0.1
            )


if __name__ == "__main__":
    unittest.main()
