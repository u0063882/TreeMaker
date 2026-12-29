"""Interactive playback of registered maps, real or simulated, as they build up."""
import json
from pathlib import Path
import time as clock
import numpy as np
import pyvista as pv
from pyvista.plotting.mapper import PointGaussianMapper
from scipy.spatial import cKDTree
from .mapping import height_above_ground

GROUND = .2  # m, points below count as ground
BESIDE = 2.5  # m from the path, the rows next to it
DOT = .011  # m, drawn width of a point; maps keep 1 cm detail on nearby branches
GROUND_DOT = .04  # m, wider, as maps keep one ground point per 4 cm
SURE = 3  # returns for a well-supported point
GREY, ACCENT, BACKGROUND = (205, 205, 205), (255, 0, 150), (255, 255, 255)
ORIGIN = {False: (" REAL DATA ", (.1, .35, .7)), True: (" SIMULATED ", (.75, .3, .05)), None: (" ORIGIN UNKNOWN ", (.4, .4, .4))}
PALETTE = {"height": "viridis", "time": "plasma", "path": "viridis_r"}  # readable with colour-blindness


def colours(values, limits, palette, ground):
    from matplotlib import colormaps
    scaled = np.clip((values-limits[0])/max(limits[1]-limits[0], 1e-9), 0, 1)
    # Lightened, as depth shading darkens; neutral ground, so that only standing things have colour.
    out = ((.25+.75*colormaps[palette](scaled)[:, :3])*255).astype(np.uint8)
    out[ground] = GREY
    return out


def is_map_folder(folder):
    return (Path(folder)/"map.vtp").is_file() and (Path(folder)/"trajectory.tum").is_file()


class RegisteredMap:
    """Output folder of experimental/slam.py, with its points in order of frame."""

    def __init__(self, folder):
        folder = Path(folder)
        if not is_map_folder(folder):
            raise FileNotFoundError(f"no map.vtp and trajectory.tum in {folder}")
        track = np.loadtxt(folder/"trajectory.tum", ndmin=2)
        cloud = pv.read(folder/"map.vtp")
        frame = np.asarray(cloud["frame"]).astype(int)
        order = np.argsort(frame, kind="stable")
        self.name, self.time, self.position = folder.name, track[:, 0], track[:, 1:4]
        self.points, self.frame = np.asarray(cloud.points, dtype=np.float32)[order], frame[order]
        height = height_above_ground(self.points.astype(float))
        self.ground = height < GROUND
        self.values = {"height": height, "time": self.time[np.minimum(self.frame, len(self.time)-1)]}
        for name in ("reflectivity", "signal", "near_ir"):
            if name in cloud.point_data and np.ptp(cloud[name]) > 0:
                values = np.asarray(cloud[name], dtype=float)[order]
                self.values[name] = np.log10(1+values) if name != "reflectivity" else values
        self.shift = np.asarray(cloud["sharp_shift"], dtype=np.float32)[order] if "sharp_shift" in cloud.point_data else None
        self.sure = np.asarray(cloud["hits"])[order] >= SURE if "hits" in cloud.point_data else np.ones(len(order), dtype=bool)
        self.values["path"] = cKDTree(self.position[:, :2]).query(self.points[:, :2], workers=2)[0]
        self.simulated = None  # unknown without a report
        if (folder/"report.json").is_file():
            self.simulated = json.loads((folder/"report.json").read_text(encoding="utf-8")).get("simulated")
        self.moving = None
        if (folder/"moving.vtp").is_file():
            gone = pv.read(folder/"moving.vtp")
            first = np.asarray(gone["frame"]).astype(int)
            turn = np.argsort(first, kind="stable")
            self.moving = np.asarray(gone.points, dtype=np.float32)[turn], first[turn]
        standing = height[~self.ground] if (~self.ground).any() else height
        self.limits = {k: (GROUND, max(float(np.percentile(standing, 99)), GROUND+.1)) if k == "height" else (0., 10.) if k == "path" else tuple(np.percentile(v, [2, 98])+[0, 1e-6]) for k, v in self.values.items()}


def depth_shading():
    """Eye-dome lighting in a buffer of its own: PyVista's version wipes the maps to the left of it."""
    from vtkmodules.vtkRenderingOpenGL2 import vtkEDLShading, vtkFramebufferPass, vtkRenderStepsPass
    shading, buffer = vtkEDLShading(), vtkFramebufferPass()
    shading.SetDelegatePass(vtkRenderStepsPass())
    buffer.SetDelegatePass(shading)
    return buffer


def dots(points, widths, colour, scale=1.):
    """Flat discs with a width in metres, so that zooming does not change how thick things look."""
    cloud = pv.PolyData(points)
    cloud["value"] = np.broadcast_to(np.asarray(colour, dtype=np.uint8), (len(points), 3)).copy()
    cloud["radius"] = np.broadcast_to(np.asarray(widths, dtype=np.float32)/2, len(points)).copy()
    mapper = PointGaussianMapper(emissive=False)
    mapper.dataset = cloud
    mapper.set_scalars(cloud["value"], "value", rgb=True)
    mapper.SetSplatShaderCode("//VTK::Color::Impl\nif (dot(offsetVCVSOutput.xy, offsetVCVSOutput.xy) > 1.0) discard;\n")
    mapper.SetScaleArray("radius")
    mapper.SetScaleTableSize(0)
    mapper.scale_factor = scale
    return mapper


class Overlay:
    """Text in a layer of its own, so that depth shading does not draw halos around the letters."""

    def __init__(self, plot, origins):
        self.plot, columns = plot, len(origins)
        self.layer = pv._vtk.vtkRenderer()
        self.layer.SetLayer(plot.render_window.GetNumberOfLayers())
        self.layer.InteractiveOff()
        plot.render_window.SetNumberOfLayers(self.layer.GetLayer()+1)
        plot.render_window.AddRenderer(self.layer)
        self.status = [self._text(i/columns, 1., top=True) for i in range(columns)]
        self.origin = [self._text(i/columns, 1., top=True) for i in range(columns)]
        for actor, origin in zip(self.origin, origins):
            text, colour = ORIGIN[origin]
            actor.SetInput(text)
            actor.GetTextProperty().SetColor(1, 1, 1)
            actor.GetTextProperty().SetBackgroundColor(colour)
            actor.GetTextProperty().SetBackgroundOpacity(1)
        self.keys = self._text(0., 0., top=False)

    def _text(self, x, y, top):
        actor = pv._vtk.vtkTextActor()
        actor.GetPositionCoordinate().SetCoordinateSystemToNormalizedViewport()
        actor.SetPosition(x+.008, y-.012 if top else y+.012)
        style = actor.GetTextProperty()
        style.SetFontFamilyToCourier()
        style.BoldOn()
        style.SetColor(.1, .1, .1)
        style.SetBackgroundColor(1, 1, 1)
        style.SetBackgroundOpacity(.88)
        style.SetLineSpacing(1.15)
        style.SetVerticalJustificationToTop() if top else style.SetVerticalJustificationToBottom()
        self.layer.AddViewProp(actor)
        return actor

    def write(self, status, keys):
        size = int(np.clip(self.plot.window_size[1]/52, 13, 26))  # grows with the window
        for actor, text in zip([*self.status, self.keys], [*status, keys]):
            actor.SetInput(text)
            actor.GetTextProperty().SetFontSize(size)
        for origin, actor in zip(self.origin, self.status):  # the label stands above the status
            origin.GetTextProperty().SetFontSize(round(1.25*size))
            actor.SetPosition(actor.GetPosition()[0], .988-1.9*size/self.plot.window_size[1])


class MapPlayer:
    """Draws one or more maps side by side at the same moment of their run.

    Points are loaded once in groups of frames and then only shown or hidden,
    so that stepping stays quick for maps of millions of points.
    """

    def __init__(self, plot, maps, *, mode="height", dot=DOT, max_groups=600, finished=False):
        self.plot, self.maps, self.dot = plot, maps, dot
        self.modes = [m for m in maps[0].values if all(m in x.values for x in maps)]
        if mode not in self.modes:
            raise ValueError(f"{mode} not stored in these maps; available: {', '.join(self.modes)}")
        self.depth, self.show_moving, self.branches = False, False, "measured"
        self.only_beside, self.scale = False, 1.
        self.mode, self.show_ground, self.time, self.playing = mode, True, 0., not finished
        self.duration = max(m.time[-1] for m in maps)
        self.groups, self.counts, self.show_keys = [], [], True
        self.overlay = Overlay(plot, [m.simulated for m in maps])
        for column, m in enumerate(maps):
            plot.subplot(0, column)
            plot.set_background(BACKGROUND, all_renderers=False)
            edges = np.unique(np.linspace(0, len(m.time), min(len(m.time), max_groups)+1).astype(int))
            bounds = np.searchsorted(m.frame, edges)
            bounds[-1] = len(m.frame)
            group = [(first, slice(a, b), pv.Actor(mapper=pv.DataSetMapper())) for first, a, b in zip(edges, bounds, bounds[1:]) if b > a]
            for _, _, actor in group:
                actor.prop.lighting = False
                plot.add_actor(actor, reset_camera=False, render=False)
            self.groups.append(group)
            self.counts.append([0]*len(group))
            plot.add_axes(color="white")
        self.refresh()
        for column, m in enumerate(maps):
            plot.subplot(0, column)
            plot.view_isometric()
            near = np.linalg.norm(m.points[:, :2]-m.position[:, :2].mean(0), axis=1) < 12
            aim = near & ~m.ground
            plot.reset_camera(bounds=pv.PolyData(m.points[aim] if aim.any() else m.points).bounds)
        self.show(self.duration if finished else 0.)

    def refresh(self):
        """Load points and colours after a change of colouring or ground."""
        for m, group, counts in zip(self.maps, self.groups, self.counts):
            for i, (_, part, actor) in enumerate(group):
                keep = np.ones(part.stop-part.start, dtype=bool) if self.show_ground else ~m.ground[part]
                if self.branches == "3+ hits":
                    keep &= m.sure[part] | m.ground[part]
                if self.only_beside:
                    keep &= m.values["path"][part] < BESIDE
                counts[i] = int(keep.sum())
                if not counts[i]:
                    continue  # show() leaves an empty group invisible
                points = m.points[part][keep]
                if self.branches == "sharp" and m.shift is not None:
                    points = points+m.shift[part][keep]
                ground = m.ground[part][keep]
                colour = colours(m.values[self.mode][part][keep], m.limits[self.mode], PALETTE.get(self.mode, "viridis"),
                                 ground & (self.mode in PALETTE))
                actor.mapper = dots(points, np.where(ground, GROUND_DOT, self.dot), colour, self.scale)

    def index(self, column):
        """Last frame of a map at the present time."""
        return max(int(np.searchsorted(self.maps[column].time, self.time+1e-6, side="right"))-1, 0)

    def show(self, time=None):
        if time is not None:
            self.time = float(np.clip(time, 0, self.duration))
        status = []
        for column, (m, group) in enumerate(zip(self.maps, self.groups)):
            k = self.index(column)
            visible = 0
            for (first, _, actor), count in zip(group, self.counts[column]):
                on = bool(first <= k and count)
                actor.SetVisibility(on)
                visible += count*on
            self.plot.subplot(0, column)
            if self.show_moving and m.moving is not None and (count := np.searchsorted(m.moving[1], k, side="right")):
                actor = pv.Actor(mapper=dots(m.moving[0][:count], GROUND_DOT, ACCENT, self.scale))
                actor.prop.lighting = False
                self.plot.add_actor(actor, name=f"moving{column}", reset_camera=False, render=False)
            else:
                self.plot.remove_actor(f"moving{column}", reset_camera=False, render=False)
            if k:
                self.plot.add_mesh(pv.lines_from_points(m.position[:k+1]), color="red", line_width=7, name=f"path{column}", reset_camera=False, render=False)
            else:
                self.plot.remove_actor(f"path{column}", reset_camera=False, render=False)
            self.plot.add_mesh(pv.Sphere(radius=.2, center=m.position[k]), color="red", name=f"sensor{column}", reset_camera=False, render=False)
            state = "playing" if self.playing else "finished map" if self.time >= self.duration else "paused"
            status.append(f" {m.name} \n {m.time[k]:.1f} / {m.time[-1]:.1f} s, {state} \n {visible:,} points ")
        self.overlay.write(status, self.key_text())
        self.plot.render()

    def key_text(self):
        """One key per line, with its present state."""
        if not self.show_keys:
            return " H  Show keys "
        on = lambda value: "on" if value else "off"
        rows = [("Space", "Play / pause", ""), ("Left Right", "Step 0.1 s", ""), ("Down Up", "Step 5 s", ""),
                ("Home End", "Start / finished map", ""), None,
                ("M", "Colour by", self.mode), ("G", "Ground", on(self.show_ground)),
                ("N", "Only rows beside path", on(self.only_beside)), ("S", "Branches", self.branches),
                ("O", "Removed people (pink)", on(self.show_moving)), ("D", "Depth shading", on(self.depth)),
                ("+ -", "Point width", f"{1000*self.dot*self.scale:.0f} mm"), None, ("R", "Reset camera", ""), ("H", "Hide keys", "")]
        return "\n".join(" " if row is None else f" {row[0]:<11}{row[1]:<25}{row[2]:<13}" for row in rows)

    # Controls
    def toggle_keys(self):
        self.show_keys = not self.show_keys
        self.show()

    def tick(self, seconds):
        if self.playing:
            if self.time+seconds >= self.duration:
                self.playing = False  # stay on the finished map
            self.show(self.time+seconds)

    def toggle(self):
        self.playing = not self.playing
        self.show(0. if self.playing and self.time >= self.duration else None)

    def jump(self, time):
        self.playing = False
        self.show(time)

    def recolor(self):
        self.mode = self.modes[(self.modes.index(self.mode)+1) % len(self.modes)]
        self.refresh()
        self.show()

    def toggle_depth(self):
        """Darken points behind an edge, so that single branches and trunks stand out."""
        self.depth = not self.depth
        for column in range(len(self.maps)):
            self.plot.renderers[column].SetPass(depth_shading() if self.depth else None)
        self.show()

    def next_branches(self):
        """Points as measured; pulled together across branches (needs a map with sharp_shift);
        or as measured without standing points that were hit only once or twice."""
        choices = ["measured", *["sharp"]*any(m.shift is not None for m in self.maps), "3+ hits"]
        self.branches = choices[(choices.index(self.branches)+1) % len(choices)]
        self.refresh()
        self.show()

    def toggle_beside(self):
        """Show only what stands next to the path, without the rows behind."""
        self.only_beside = not self.only_beside
        self.refresh()
        self.show()

    def resize(self, factor):
        self.scale *= factor
        for (_, _, actor), count in ((g, c) for group, counts in zip(self.groups, self.counts) for g, c in zip(group, counts)):
            if count:
                actor.mapper.scale_factor = self.scale
        self.show()

    def toggle_moving(self):
        self.show_moving = not self.show_moving
        self.show()

    def toggle_ground(self):
        self.show_ground = not self.show_ground
        self.refresh()
        self.show()


def run_timer(plot, tick, fps):
    """Show the window and call tick() at the given rate until it is closed."""
    # Initialize and map the window before creating the Windows timer.
    plot.show(interactive_update=True, auto_close=False)
    interactor = plot.iren.interactor

    def on_timer(obj, event):
        if not plot._closed and not obj.GetDone():
            tick()
    observer = interactor.AddObserver("TimerEvent", on_timer)
    timer = interactor.CreateRepeatingTimer(max(1, round(1000/fps)))
    if not timer:
        plot.close()
        raise RuntimeError("VTK could not create playback timer")
    try:
        plot.iren.start()
    finally:
        interactor.RemoveObserver(observer)
        interactor.DestroyTimer(timer)
        plot.close()


def view_maps(folders, *, mode="height", fps=10., speed=1., dot=DOT, finished=False):
    maps = [RegisteredMap(f) for f in folders]
    plot = pv.Plotter(shape=(1, len(maps)), title="Registered point clouds")
    player = MapPlayer(plot, maps, mode=mode, dot=dot, finished=finished)
    player.toggle_depth()
    for key, action in (("space", player.toggle), ("m", player.recolor), ("g", player.toggle_ground), ("d", player.toggle_depth), ("s", player.next_branches), ("n", player.toggle_beside),
                        ("plus", lambda: player.resize(1.25)), ("minus", lambda: player.resize(.8)), ("o", player.toggle_moving), ("h", player.toggle_keys),
                        ("Left", lambda: player.jump(player.time-.1)), ("Right", lambda: player.jump(player.time+.1)),
                        ("Down", lambda: player.jump(player.time-5)), ("Up", lambda: player.jump(player.time+5)),
                        ("Home", lambda: player.jump(0)), ("End", lambda: player.jump(player.duration))):
        plot.add_key_event(key, action)
    last = [clock.perf_counter()]

    def tick():
        # Follow the clock, so that a slow picture does not slow the playback.
        now = clock.perf_counter()
        passed, last[0] = min(now-last[0], 1.), now
        player.tick(speed*passed)
    run_timer(plot, tick, fps)
