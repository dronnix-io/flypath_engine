"""DJI Pilot 2 (enterprise) planning rules, kept apart from consumer planning.

Consumer planning (grid, planning, corridor, ...) never calls into this
package. It reproduces how DJI Pilot 2 lays out and estimates its own routes,
so an enterprise System mission shows the numbers Pilot 2 shows on the
controller. The rules were measured from native Pilot 2 mapping routes saved on
an RC Plus 2; see docs/contract.md.
"""

from .area_route import DIRECTION_CONVENTION, plan_enterprise_area
from .oblique_route import plan_enterprise_oblique
from .strip_route import plan_enterprise_strip

__all__ = ("DIRECTION_CONVENTION", "plan_enterprise_area", "plan_enterprise_oblique",
           "plan_enterprise_strip")
