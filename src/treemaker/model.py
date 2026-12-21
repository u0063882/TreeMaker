from dataclasses import dataclass, field
import numpy as np

@dataclass
class Branch:
    id: int
    parent_id: int | None
    attachment_s: float
    role: str
    wood_class: str
    centerline: np.ndarray
    radii: np.ndarray
    order: int
    end_type: str = "natural"

    @property
    def length(self):
        return float(np.linalg.norm(np.diff(self.centerline, axis=0), axis=1).sum())

    def at(self, s):
        arc = np.r_[0., np.cumsum(np.linalg.norm(np.diff(self.centerline, axis=0), axis=1))]
        i = min(max(np.searchsorted(arc, s, side="right") - 1, 0), len(arc)-2)
        f = np.clip((s-arc[i])/(arc[i+1]-arc[i]), 0, 1)
        p = self.centerline[i]*(1-f)+self.centerline[i+1]*f
        t = self.centerline[i+1]-self.centerline[i]
        return p, t/np.linalg.norm(t), float(self.radii[i]*(1-f)+self.radii[i+1]*f)

@dataclass
class Tree:
    seed: int
    parameters: dict
    branches: list[Branch] = field(default_factory=list)
    system: str = "chandelier"

    def add(self, parent, s, role, points, radii, order, wood="mature", end="natural"):
        b = Branch(len(self.branches), None if parent is None else parent.id,
                   s, role, wood, np.asarray(points), np.asarray(radii), order, end)
        self.branches.append(b)
        return b
