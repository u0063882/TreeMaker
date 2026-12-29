import sys
from pathlib import Path
import numpy as np
import pytest
import pyvista as pv
from treemaker.slam.viewer import GREY, MapPlayer, RegisteredMap, colours

sys.path.insert(0, str(Path(__file__).parents[1]/"experimental"))


def write_map(folder, frames, channels=False):
    folder.mkdir()
    rng = np.random.default_rng(1)
    t = np.arange(frames)*.1
    np.savetxt(folder/"trajectory.tum", np.c_[t, t, 0*t, 0*t+1.8, np.zeros((frames, 3)), np.ones(frames)], header="time_s x y z")
    ground = np.c_[rng.uniform(0, 4, (3000, 2)), np.zeros(3000)]
    post = np.c_[np.full((300, 2), 2.), np.linspace(.3, 3, 300)]
    cloud = pv.PolyData(np.r_[ground, post])
    cloud["frame"] = rng.integers(0, frames, 3300).astype(np.uint32)  # deliberately unsorted
    if channels:
        cloud["reflectivity"] = rng.integers(0, 255, 3300).astype(np.uint8)
    cloud.save(folder/"map.vtp")
    return folder


def shown(player, column):
    return sum(n for (_, _, a), n in zip(player.groups[column], player.counts[column]) if a.GetVisibility())


@pytest.mark.parametrize("max_groups", [600, 7])
def test_map_builds_up_in_frame_order(tmp_path, max_groups):
    m = RegisteredMap(write_map(tmp_path/"a", 30))
    assert np.all(np.diff(m.frame) >= 0)
    player = MapPlayer(pv.Plotter(off_screen=True, shape=(1, 1)), [m], max_groups=max_groups)
    counts = []
    for t in (0, 1, 2, 99):
        player.show(t)
        counts.append(shown(player, 0))
    assert counts == sorted(counts) and counts[0] < counts[1] < counts[-1] == 3300
    if max_groups == 600:
        player.show(1)
        assert shown(player, 0) == (m.frame <= 10).sum()
    player.plot.close()


def test_side_by_side_shares_time_and_common_colours(tmp_path):
    maps = [RegisteredMap(write_map(tmp_path/"real", 30, channels=True)), RegisteredMap(write_map(tmp_path/"sim", 10))]
    player = MapPlayer(pv.Plotter(off_screen=True, shape=(1, 2)), maps)
    assert player.modes == ["height", "time", "path"]
    player.show(2.)
    assert player.index(0) == 20 and player.index(1) == 9  # the shorter run stays complete
    with pytest.raises(ValueError, match="reflectivity not stored"):
        MapPlayer(pv.Plotter(off_screen=True, shape=(1, 2)), maps, mode="reflectivity")
    player.plot.close()


def test_controls(tmp_path):
    m = RegisteredMap(write_map(tmp_path/"a", 30, channels=True))
    player = MapPlayer(pv.Plotter(off_screen=True, shape=(1, 1)), [m])
    player.tick(.5)
    assert player.time == .5
    player.toggle()
    player.tick(.5)
    assert player.time == .5
    player.jump(player.duration)
    player.toggle_ground()
    assert shown(player, 0) == (~m.ground).sum() == 300
    while player.mode != "reflectivity":
        player.recolor()
    assert player.mode == "reflectivity"
    player.toggle()  # play again from the start
    assert player.playing and player.time == 0
    player.tick(99)
    assert not player.playing and player.time == player.duration
    player.plot.close()


def test_ground_is_grey_and_removed_people_can_be_shown(tmp_path):
    folder = write_map(tmp_path/"a", 30)
    gone = pv.PolyData(np.random.default_rng(0).uniform(0, 1, (60, 3)))
    gone["frame"] = np.repeat(np.arange(30), 2).astype(np.uint32)
    gone.save(folder/"moving.vtp")
    m = RegisteredMap(folder)
    shades = colours(m.values["height"], m.limits["height"], "viridis", m.ground)
    assert (shades[m.ground] == GREY).all() and len(np.unique(shades[~m.ground], axis=0)) > 20
    player = MapPlayer(pv.Plotter(off_screen=True, shape=(1, 1)), [m])
    player.show(1.)
    assert "moving0" not in player.plot.renderer.actors
    player.toggle_moving()
    mapper = player.plot.renderer.actors["moving0"].mapper
    mapper.Update()  # VTK fills it when drawing
    assert mapper.GetInputDataObject(0, 0).GetNumberOfPoints() == 22
    player.toggle_depth(), player.toggle_depth()
    player.plot.close()


def test_sharp_view_hides_points_hit_once(tmp_path):
    folder = write_map(tmp_path/"a", 30)
    cloud = pv.read(folder/"map.vtp")
    cloud["hits"] = np.r_[np.ones(3150), np.full(150, 5)].astype(np.uint32)  # half of the post is well supported
    cloud.save(folder/"map.vtp")
    player = MapPlayer(pv.Plotter(off_screen=True, shape=(1, 1)), [RegisteredMap(folder)], finished=True)
    player.next_branches()  # no sharpened positions in this map
    assert player.branches == "3+ hits" and shown(player, 0) == 3000+150
    player.toggle_ground()
    assert shown(player, 0) == 150
    player.maps[0].sure[:] = False
    player.refresh(), player.show()
    assert shown(player, 0) == 0
    player.plot.close()


def test_points_keep_their_width_in_metres_when_zooming(tmp_path):
    folder = write_map(tmp_path/"a", 5)
    cloud = pv.PolyData(np.r_[[[2., 2., 0.], [2.5, 2., 0.]], np.c_[np.full((400, 2), 2.), np.linspace(1, 3, 400)]])
    cloud["frame"] = np.zeros(cloud.n_points, dtype=np.uint32)
    cloud.save(folder/"map.vtp")
    player = MapPlayer(pv.Plotter(off_screen=True, shape=(1, 1), window_size=(800, 800)), [RegisteredMap(folder)], finished=True)
    player.toggle_keys()
    player.plot.remove_actor("path0"), player.plot.remove_actor("sensor0")
    camera = player.plot.renderers[0].camera
    camera.up = (0, 0, 1)

    def width(distance):
        camera.focal_point, camera.position = (2, 2, 2), (2+distance, 2, 2)
        player.plot.renderers[0].ResetCameraClippingRange()
        player.plot.render()
        post = player.plot.screenshot(None, return_img=True)[395:405, 200:600].min(2) < 250
        return post.sum(1).mean()*2*distance*np.tan(np.radians(camera.view_angle)/2)/800
    assert width(.3) == pytest.approx(.011, abs=.001)
    assert width(1.5) == pytest.approx(.011, abs=.002)
    player.resize(2)
    assert width(.5) == pytest.approx(.022, abs=.002)
    player.toggle_keys()
    assert "22 mm" in player.overlay.keys.GetInput()
    player.toggle_ground()
    assert width(.5) == pytest.approx(.022, abs=.002)  # kept when points are loaded again
    player.plot.close()


def test_key_list_shows_present_state_and_can_be_hidden(tmp_path):
    player = MapPlayer(pv.Plotter(off_screen=True, shape=(1, 1)), [RegisteredMap(write_map(tmp_path/"a", 30))], finished=True)
    row = lambda key: next(r.split() for r in player.overlay.keys.GetInput().splitlines() if r.split()[:1] == [key])
    for key, action in (("G", player.toggle_ground), ("N", player.toggle_beside),
                        ("O", player.toggle_moving), ("D", player.toggle_depth)):
        before = row(key)[-1]
        action()
        assert {before, row(key)[-1]} == {"on", "off"}
    player.recolor()
    assert row("M")[-1] == player.mode == "time"
    player.toggle_keys()
    assert player.overlay.keys.GetInput().split() == ["H", "Show", "keys"]
    player.plot.close()


def test_each_map_is_labelled_real_or_simulated(tmp_path):
    folders = [write_map(tmp_path/n, 10) for n in ("a", "b", "c")]
    (folders[0]/"report.json").write_text('{"simulated": false}')
    (folders[1]/"report.json").write_text('{"simulated": true}')
    player = MapPlayer(pv.Plotter(off_screen=True, shape=(1, 3)), [RegisteredMap(f) for f in folders])
    assert [a.GetInput().strip() for a in player.overlay.origin] == ["REAL DATA", "SIMULATED", "ORIGIN UNKNOWN"]
    player.plot.close()


def test_depth_shading_keeps_every_map_visible(tmp_path):
    maps = [RegisteredMap(write_map(tmp_path/n, 10)) for n in "abc"]
    player = MapPlayer(pv.Plotter(off_screen=True, shape=(1, 3), window_size=(900, 500)), maps, finished=True)
    player.toggle_keys()
    for _ in range(3):
        player.toggle_depth()
        picture = player.plot.screenshot(None, return_img=True)[120:450]
        drawn = [(picture[:, 300*i+5:300*i+295].min(2) < 230).mean() for i in range(3)]
        assert min(drawn) > .02 and max(drawn) < 1.3*min(drawn)
    player.plot.close()


def test_sharp_view_moves_points_and_back(tmp_path):
    folder = write_map(tmp_path/"a", 1)
    cloud = pv.read(folder/"map.vtp")
    cloud["sharp_shift"] = np.tile(np.float32([0, .01, 0]), (cloud.n_points, 1))
    cloud.save(folder/"map.vtp")
    player = MapPlayer(pv.Plotter(off_screen=True, shape=(1, 1)), [RegisteredMap(folder)], finished=True)

    def drawn():
        mapper = player.groups[0][0][2].mapper
        mapper.Update()  # VTK fills it when drawing
        return np.array(pv.wrap(mapper.GetInputDataObject(0, 0)).points)
    before = drawn()
    player.next_branches()
    assert player.branches == "sharp" and np.allclose(drawn()-before, [0, .01, 0], atol=1e-6)
    player.next_branches(), player.next_branches()
    assert player.branches == "measured" and np.allclose(drawn(), before)
    player.plot.close()


def test_finished_map_opens_complete_and_can_be_played(tmp_path):
    maps = [RegisteredMap(write_map(tmp_path/"real", 30)), RegisteredMap(write_map(tmp_path/"sim", 10))]
    player = MapPlayer(pv.Plotter(off_screen=True, shape=(1, 2)), maps, finished=True)
    assert not player.playing and shown(player, 0) == shown(player, 1) == 3300
    player.tick(1)
    assert player.time == player.duration
    player.toggle()
    assert player.playing and player.time == 0 and shown(player, 0) < 3300
    player.plot.close()


def test_viewer_command_accepts_maps_and_rejects_mixtures(tmp_path, monkeypatch, capsys):
    import scan_viewer
    a, b = write_map(tmp_path/"a", 5), write_map(tmp_path/"b", 5)
    calls = []
    monkeypatch.setattr(scan_viewer, "view_maps", lambda folders, **k: calls.append((folders, k)))
    monkeypatch.setattr(sys, "argv", ["scan_viewer.py", str(a), str(b), "--color", "time", "--finished"])
    scan_viewer.main()
    assert calls[0][0] == [a, b] and calls[0][1]["mode"] == "time" and calls[0][1]["dot"] == .011 and calls[0][1]["finished"]
    monkeypatch.setattr(sys, "argv", ["scan_viewer.py", str(a), str(tmp_path)])
    with pytest.raises(SystemExit):
        scan_viewer.main()
    assert "only be combined" in capsys.readouterr().err
