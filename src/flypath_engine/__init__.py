"""Pure Python mission-planning core shared by FlyPath products."""

__version__ = "2.4.0"

from .planning import PlanningError, plan_2d
from .oblique import plan_oblique
from .orbit import plan_orbit
from .panorama import plan_panorama
from .corridor import plan_corridor, corridor_sample_points
from .enterprise import plan_enterprise_area, plan_enterprise_oblique, plan_enterprise_strip
from .route import boustrophedon_route, split_by_waypoint_count, split_waypoints

__all__ = (
    "__version__",
    "PlanningError",
    "boustrophedon_route",
    "plan_2d",
    "plan_oblique",
    "plan_orbit",
    "plan_panorama",
    "plan_corridor",
    "plan_enterprise_area",
    "plan_enterprise_oblique",
    "plan_enterprise_strip",
    "corridor_sample_points",
    "split_by_waypoint_count",
    "split_waypoints",
)
