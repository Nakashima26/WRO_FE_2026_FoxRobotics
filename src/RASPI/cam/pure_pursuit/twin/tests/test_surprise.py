"""Altura desde imágenes y puntuación del lado original, sin verdad al detector."""
import math
import numpy as np
import pytest
from vision import Vision
from pure_pursuit import config as C
from pure_pursuit.surprise import SurpriseInterpreter, estimate_height
from pure_pursuit.wro_field import Sign, randomize, surprise_candidates, with_surprise, _heading
from pure_pursuit.twin.camera import CameraModel
from pure_pursuit.twin.params import TwinParams
from pure_pursuit.twin.surprise import SurpriseJudge


@pytest.mark.parametrize('direction', ['CW', 'CCW'])
@pytest.mark.parametrize('visible', ['Red', 'Green'])
@pytest.mark.parametrize('height', [50, 100, 150])
def test_rendered_height_and_driving_color(direction, visible, height):
    params = TwinParams(); cam = CameraModel(params.camera, params); bev, _ = cam.build_bev()
    field = randomize(1); sign = Sign(0, 1000, visible, 'N', 'X1', height_mm=height)
    field.signs = [sign]; field.barriers = []
    vis = Vision(open_cam=False); vis.min_contour_area = C.SURPRISE_MIN_CONTOUR_AREA
    interpreter = SurpriseInterpreter()
    heading = _heading('N', direction); a = math.radians(heading)
    for distance in range(1100, 499, -25):
        image = cam.render_camera(field, sign.x-distance*math.sin(a), sign.y-distance*math.cos(a), heading)
        _, positions = vis.detect_on(image)
        assert len(positions[visible]) == 1, (height, visible, distance, positions)
        for _ in range(C.SURPRISE_CONFIRM_FRAMES):
            logical = interpreter.interpret(positions, bev, image.shape)
        expected = visible if height == 100 else ('Green' if visible == 'Red' else 'Red')
        assert len(logical[expected]) == 1, interpreter.observations
        assert interpreter.observations[0]['visible'] == visible
        assert interpreter.observations[0]['confirmed_mm'] == height


@pytest.mark.parametrize('height', [50, 100, 150])
def test_metric_height_from_vertical_projection(height):
    params = TwinParams(); cam = CameraModel(params.camera, params); bev, _ = cam.build_bev()
    for distance in (900, 1200, 1500):
        points = np.array([[0, distance, -params.camera.height_mm], [0, distance, height-params.camera.height_mm]])
        bottom, top = cam._project(points @ cam._robot_to_cam.T)
        box = (bottom[0]-10, top[1], 21, bottom[1]-top[1]+1)
        z = estimate_height(bev, box, (480,640,3), camera_ground=(params.camera.right_mm, params.camera.forward_from_rear_axle_mm-params.vehicle.wheelbase_mm))
        assert z == pytest.approx(height, abs=0.01)


def test_clipped_unknown_is_not_published_as_normal():
    p = TwinParams(); cam=CameraModel(p.camera,p); bev,_=cam.build_bev(); interpreter=SurpriseInterpreter()
    for _ in range(5):
        out=interpreter.interpret({'Red':[(0,100,50,50)],'Green':[]},bev,(480,640,3))
        assert not out['Red'] and not out['Green']


@pytest.mark.parametrize('seed', range(1,25))
def test_randomized_special_is_eligible_and_preserves_layout(seed):
    base=randomize(seed, start='cajon'); eligible=surprise_candidates(base)
    assert eligible
    for height in (50,150):
        modified=with_surprise(base,eligible[-1],height)
        assert [(s.x,s.y,s.seat,s.section) for s in modified.signs] == [(s.x,s.y,s.seat,s.section) for s in base.signs]
        assert sum(s.original_color is not None for s in modified.signs)==1
        for a,b in zip(base.signs,modified.signs): assert b.driving_color==a.color
        assert base.signs[eligible[-1]].original_color is None
    first=next(i for i in range(len(base.signs)) if i not in eligible)
    with pytest.raises(ValueError): with_surprise(base,first,50)
    with pytest.raises(ValueError): with_surprise(base,eligible[0],100)


@pytest.mark.parametrize('direction',['CW','CCW'])
@pytest.mark.parametrize('original',['Red','Green'])
def test_judge_uses_original_color_retains_points_and_stops_scoring(direction,original):
    sign=Sign(0,0,'Green' if original=='Red' else 'Red','N','X1',50,original)
    judge=SurpriseJudge(sign,direction); h=math.radians(_heading('N',direction)); sh,ch=math.sin(h),math.cos(h)
    def position(along,lat): return along*sh+lat*ch,along*ch-lat*sh
    lat=100 if original=='Red' else -100
    for lap in range(3):
        judge.update(*position(-10,lat),lap*4,lap*10)
        event=judge.update(*position(10,lat),lap*4,lap*10+1)
        assert event['correct']
        judge.update(*position(-10,lat),lap*4,lap*10+2)
        assert judge.update(*position(10,lat),lap*4,lap*10+3) is None
    assert judge.report()['surprise_points']==15
    judge=SurpriseJudge(sign,direction)
    judge.update(*position(-10,lat),0,0); judge.update(*position(10,lat),0,1)
    judge.update(*position(-10,-lat),4,10); event=judge.update(*position(10,-lat),4,11)
    assert not event['correct'] and judge.failed and judge.report()['surprise_points']==5
    judge.update(*position(-10,lat),8,20)
    assert judge.update(*position(10,lat),8,21) is None


def test_seat_memory_survives_lap_and_go_clears_it():
    from types import SimpleNamespace
    from pure_pursuit.wro_field import section_to_world, SEATS
    p=TwinParams(); cam=CameraModel(p.camera,p); bev,_=cam.build_bev(); field=randomize(1)
    sx,sy=section_to_world('N',*SEATS['X1'])
    field.signs=[Sign(sx,sy,'Green','N','X1',50)]; field.barriers=[]
    vision=Vision(open_cam=False); vision.min_contour_area=200
    interpreter=SurpriseInterpreter()
    dm=SimpleNamespace(direction='CW',pose_xy=(sx-900,sy),_view_heading=90)
    image=cam.render_camera(field,*dm.pose_xy,90); _,positions=vision.detect_on(image)
    for _ in range(3):out=interpreter.interpret(positions,bev,image.shape,dm)
    assert out['Red'] and interpreter.seats[('N','X1')]==('Green',50)
    for _ in range(8):interpreter.interpret({'Red':[],'Green':[]},bev,image.shape,dm)
    # Nueva vuelta: la clasificación vuelve en el primer cuadro por asiento.
    assert interpreter.interpret(positions,bev,image.shape,dm)['Red']
    interpreter.reset()
    assert not interpreter.seats
    assert not interpreter.interpret(positions,bev,image.shape,dm)['Red']


def test_height_needs_calibration_and_runtime_rejects_color_only_roi(monkeypatch):
    from pure_pursuit.bev import BEVTransformer
    from pure_pursuit.runtime_nuevo import PPConfig,PPRuntime
    from pure_pursuit.twin.tests.test_runtime_step import FakeSerialLink
    bev=BEVTransformer(calib_path=__import__('pathlib').Path('/nonexistent-surprise.npz'))
    assert estimate_height(bev,(100,100,50,100),(480,640,3)) is None
    monkeypatch.setattr(C,'SURPRISE_RULE',True)
    with pytest.raises(ValueError,match='calibración'):
        PPRuntime(PPConfig(show_window=False),vision=Vision(open_cam=False),serial_link=FakeSerialLink(),bev=bev)
    p=TwinParams(); cam=CameraModel(p.camera,p); bev,_=cam.build_bev()
    monkeypatch.setattr(C,'ROUTE_SEAT_ROI',True)
    with pytest.raises(ValueError,match='ROUTE_SEAT_ROI'):
        PPRuntime(PPConfig(show_window=False),vision=Vision(open_cam=False),serial_link=FakeSerialLink(),bev=bev)


def test_judge_counter_boundary_does_not_drop_second_pass():
    sign=Sign(0,0,'Green','N','X1',50,'Red'); judge=SurpriseJudge(sign,'CW')
    for turns in (4,7,11):
        judge.update(-10,-100,turns,turns)
        assert judge.update(10,-100,turns,turns+0.1)['correct']
    assert judge.report()['surprise_points']==15


def test_empirical_normal_pixel_curve_and_no_extrapolation(monkeypatch):
    from pure_pursuit.calibrar_sorpresa import build_reference
    p=TwinParams(); cam=CameraModel(p.camera,p); bev,_=cam.build_bev(); field=randomize(1)
    field.signs=[Sign(0,1000,'Green','N','X1',100)]; field.barriers=[]
    frames=[cam.render_camera(field,-d,1000,90) for d in (500,700,900,1100,1300)]
    table=build_reference(frames,bev)['SURPRISE_NORMAL_HEIGHT_SAMPLES']
    monkeypatch.setattr(C,'SURPRISE_NORMAL_HEIGHT_SAMPLES',table)
    interpreter=SurpriseInterpreter()
    vis=Vision(open_cam=False); vis.min_contour_area=200
    for height in (50,100,150):
        field.signs=[Sign(0,1000,'Green','N','X1',height)]
        image=cam.render_camera(field,-1100,1000,90); _,pos=vis.detect_on(image)
        interpreter.reset()
        for _ in range(3):out=interpreter.interpret(pos,bev,image.shape,image=image)
        assert out['Green' if height==100 else 'Red']
    with pytest.raises(ValueError):
        monkeypatch.setattr(C,'SURPRISE_NORMAL_HEIGHT_SAMPLES',[(500,50),(300,70)])
        SurpriseInterpreter()


def test_occluded_special_needs_ground_support_and_preserves_known_class():
    p=TwinParams(); cam=CameraModel(p.camera,p); bev,_=cam.build_bev();field=randomize(1)
    field.signs=[Sign(0,1000,'Green','N','X1',50)];field.barriers=[]
    image=cam.render_camera(field,-900,1000,90);vis=Vision(open_cam=False);vis.min_contour_area=200
    _,pos=vis.detect_on(image);interpreter=SurpriseInterpreter()
    # La imagen sin piso no aporta prueba para una NUEVA clasificación.
    occluded=np.zeros_like(image)
    for _ in range(4):assert not interpreter.interpret(pos,bev,image.shape,image=occluded)['Red']
    for _ in range(3):out=interpreter.interpret(pos,bev,image.shape,image=image)
    assert out['Red']
    assert interpreter.interpret(pos,bev,image.shape,image=occluded)['Red']


def test_lost_foot_uses_existing_obstacle_memory():
    from pure_pursuit.obstacle_memory import ObstacleMemory
    p=TwinParams();cam=CameraModel(p.camera,p);bev,_=cam.build_bev();interpreter=SurpriseInterpreter()
    # Ya se sabe que la señal verde es especial: la memoria guarda ROJO de paso.
    memory=ObstacleMemory()
    memory.update([(220,220,'Red')],0,0)
    for _ in range(3):
        positions=interpreter.interpret({'Green':[(200,400,60,80)],'Red':[]},bev,(480,640,3))
        assert not positions['Red'] and not positions['Green']
        retained=memory.update([],0.025,0)
        assert any(o[2]=='Red' for o in retained)


def test_seat_seen_normal_is_not_flipped_to_short():
    """orillas397: rojo normal ya visto a 100 mm; en la vuelta 2 su cima oscura midió 51 mm -> no es especial."""
    from types import SimpleNamespace
    from pure_pursuit.wro_field import section_to_world, SEATS
    p=TwinParams(); cam=CameraModel(p.camera,p); bev,_=cam.build_bev(); field=randomize(1)
    sx,sy=section_to_world('N',*SEATS['X1'])
    vision=Vision(open_cam=False); vision.min_contour_area=200
    dm=SimpleNamespace(direction='CW',pose_xy=(sx-900,sy),_view_heading=90)
    interpreter=SurpriseInterpreter()
    field.signs=[Sign(sx,sy,'Green','N','X1',100)]; field.barriers=[]
    image=cam.render_camera(field,*dm.pose_xy,90); _,positions=vision.detect_on(image)
    for _ in range(3):interpreter.interpret(positions,bev,image.shape,dm)
    assert interpreter.seats[('N','X1')]==('Green',100)
    field.signs=[Sign(sx,sy,'Green','N','X1',50)]
    image=cam.render_camera(field,*dm.pose_xy,90); _,positions=vision.detect_on(image)
    for _ in range(6):out=interpreter.interpret(positions,bev,image.shape,dm)
    assert not out['Red'] and interpreter.seats[('N','X1')]==('Green',100)


def test_special_far_from_seat_binds_to_confirmed_seat():
    """orillas399-401: el cubo chico se veía a >160 mm de su asiento; se liga al único confirmado de su color cerca."""
    from types import SimpleNamespace
    from pure_pursuit.wro_field import section_to_world, SEATS
    p=TwinParams(); cam=CameraModel(p.camera,p); bev,_=cam.build_bev(); field=randomize(1)
    sx,sy=section_to_world('N',*SEATS['X1'])
    field.signs=[Sign(sx-230,sy,'Green','N','X1',50)]; field.barriers=[]
    vision=Vision(open_cam=False); vision.min_contour_area=200
    dm=SimpleNamespace(direction='CW',pose_xy=(sx-900,sy),_view_heading=90,confirmed={})
    image=cam.render_camera(field,*dm.pose_xy,90); _,positions=vision.detect_on(image)
    interpreter=SurpriseInterpreter()
    for _ in range(3):interpreter.interpret(positions,bev,image.shape,dm)
    assert interpreter.observations[0]['seat'] is None
    dm.confirmed={('N','X1'):'Green'}
    for _ in range(3):interpreter.interpret(positions,bev,image.shape,dm)
    assert interpreter.observations[0]['seat']==('N','X1') and interpreter.observations[0]['confirmed_mm']==50


def _scene_n_x1(height):
    from types import SimpleNamespace
    from pure_pursuit.wro_field import section_to_world, SEATS
    p=TwinParams(); cam=CameraModel(p.camera,p); bev,_=cam.build_bev(); field=randomize(1)
    sx,sy=section_to_world('N',*SEATS['X1'])
    field.signs=[Sign(sx,sy,'Red','N','X1',height)]; field.barriers=[]
    dm=SimpleNamespace(direction='CW',pose_xy=(sx-900,sy),_view_heading=90,confirmed={})
    image=cam.render_camera(field,*dm.pose_xy,90); vision=Vision(open_cam=False); vision.min_contour_area=200
    _,positions=vision.detect_on(image)
    return bev,image,dm,positions


def test_special_at_frame_edge_is_ignored(monkeypatch):
    """orillas413: rojo normal a x=8, girando, midió 61 mm -> no se vuelve verde."""
    import pure_pursuit.surprise as S
    bev,image,dm,positions=_scene_n_x1(100)
    x,y,w,h=positions['Red'][0]
    monkeypatch.setattr(S,'estimate_height',lambda *a,**k:61.0)
    interpreter=SurpriseInterpreter()
    edge={'Red':[(2,y,w,h)],'Green':[]}
    for _ in range(5):out=interpreter.interpret(edge,bev,image.shape,dm)
    assert not out['Green'] and not interpreter.special_columns


def test_misread_special_column_recovers_with_clean_normal(monkeypatch):
    import pure_pursuit.surprise as S
    bev,image,dm,positions=_scene_n_x1(100)
    assert C.SURPRISE_EDGE_PX <= positions['Red'][0][0] <= image.shape[1]-C.SURPRISE_EDGE_PX-positions['Red'][0][2]
    interpreter=SurpriseInterpreter()
    monkeypatch.setattr(S,'estimate_height',lambda *a,**k:52.0)
    for _ in range(3):out=interpreter.interpret(positions,bev,image.shape,dm)
    assert not out['Green'] and not interpreter.special_columns   # caja alta: la forma no es de chico
    monkeypatch.setattr(C,'SURPRISE_SMALL_HW_MAX',9.0)
    for _ in range(3):out=interpreter.interpret(positions,bev,image.shape,dm)
    assert out['Green'] and interpreter.special_columns
    monkeypatch.setattr(S,'estimate_height',lambda *a,**k:99.0)
    out=interpreter.interpret(positions,bev,image.shape,dm)
    assert out['Green']   # un solo cuadro no basta
    for _ in range(2):out=interpreter.interpret(positions,bev,image.shape,dm)
    assert out['Red'] and not out['Green'] and not interpreter.special_columns


def test_squat_small_at_frame_edge_is_special(monkeypatch):
    """orillas427: el verde chico pegado a la orilla al salir de la esquina debe confirmarse (caja ~cuadrada)."""
    import pure_pursuit.surprise as S
    bev,image,dm,positions=_scene_n_x1(100)
    x,y,w,h=positions['Red'][0]
    monkeypatch.setattr(S,'estimate_height',lambda *a,**k:58.0)
    monkeypatch.setattr(S,'ground_visible',lambda *a,**k:True)
    interpreter=SurpriseInterpreter()
    squat={'Red':[(4,y+h-w,w,w)],'Green':[]}
    for _ in range(4):out=interpreter.interpret(squat,bev,image.shape,dm)
    assert out['Green']


@pytest.mark.parametrize('flag', [False, True])
def test_side_clipped_small_counts_with_flag(monkeypatch, flag):
    """orillas562: el verde 50 de E/T1 salió de la esquina cortado en la orilla derecha (caja alta, 53-58 mm)."""
    import pure_pursuit.surprise as S
    bev,image,dm,positions=_scene_n_x1(100)
    x,y,w,h=positions['Red'][0]
    monkeypatch.setattr(S,'estimate_height',lambda *a,allow_side_clipped=False,**k:55.0 if allow_side_clipped else None)
    monkeypatch.setattr(S,'ground_visible',lambda *a,**k:True)
    monkeypatch.setattr(C,'SURPRISE_SIDE_CLIP_SMALL',flag)
    interpreter=SurpriseInterpreter()
    cut={'Red':[(image.shape[1]-w//2,y,w//2,h)],'Green':[]}   # cima y pie enteros, solo el lado cortado
    for _ in range(C.SURPRISE_CONFIRM_FRAMES):out=interpreter.interpret(cut,bev,image.shape,dm)
    assert bool(out['Green'])==flag and not out['Red']


@pytest.mark.parametrize("refinement,mixed,expected", [
    (False, True, None),
    (True, True, 50),
    (True, False, None),
])
def test_orillas440_red_face_with_background(monkeypatch, tmp_path, refinement, mixed, expected):
    from types import SimpleNamespace

    from pure_pursuit.bev import BEVTransformer

    monkeypatch.setattr(C, "SURPRISE_RED_FOREGROUND", refinement)
    monkeypatch.setattr(C, "SURPRISE_HEIGHT_TOL_MM", 14)
    bev = BEVTransformer(tmp_path / "bev_calib.npz")
    bev.H = np.array([
        [-0.658880375, -2.980203296, 449.006203811],
        [0.150740676, -5.822478452, 682.653619562],
        [0.000408156, -0.015106762, 1.0],
    ])
    bev.H_inv = np.linalg.inv(bev.H)
    # Frames 70–72 of orillas440. The recorded detection included both
    # the near red face and the wine-coloured background above it.
    frames = [
        ((373, 68, 81, 80), (408, 98, 44, 46), (-310, 718, 241.92)),
        ((351, 67, 85, 86), (384, 102, 48, 48), (-352, 697, 251.91)),
        ((287, 69, 83, 87), (319, 102, 45, 52), (-426, 679, 271.43)),
    ]
    interpreter = SurpriseInterpreter()
    for index, (box, foreground, pose) in enumerate(frames, 1):
        image = np.full((480, 640, 3), 185, dtype=np.uint8)
        x, y, w, h = box
        image[y:y+h, x:x+w] = (48, 43, 79) if mixed else (33, 44, 142)
        x, y, w, h = foreground
        image[y:y+h, x:x+w] = (33, 44, 142)
        # Ground in the foreground's foot column even where the rectangle
        # extends to meet the other object.
        image[y+h:box[1]+box[3], x:x+w] = 185
        digital = SimpleNamespace(direction="CCW", pose_xy=pose[:2], _view_heading=pose[2],
                                  confirmed={("W", "T1"): "Red"})
        logical = interpreter.interpret({"Red": [box]}, bev, image.shape, digital, image=image)
        if index < 3:
            assert not logical.get("Green")
    assert bool(logical.get("Green")) == (expected == 50)
    assert interpreter.observations[0]["confirmed_mm"] == expected
    if expected == 50:
        assert interpreter.seats[("W", "T1")] == ("Red", 50)
        assert not interpreter.special_columns


@pytest.mark.parametrize("flag", [False, True])
def test_magenta_wall_is_not_a_small_red(monkeypatch, tmp_path, flag):
    # orillas441 frames 203-205 y orillas442: pared magenta oscura de 50-63 mm
    # medida como chico. Con la bandera apagada se observa como antes.
    from types import SimpleNamespace

    from pure_pursuit.bev import BEVTransformer
    from pure_pursuit.surprise import _magenta_share
    monkeypatch.setattr(C, "SURPRISE_RED_NOT_MAGENTA", flag)
    image = np.full((60, 60, 3), 185, dtype=np.uint8)
    image[:, :] = (48, 43, 79)  # magenta oscuro: H 176, S 116, V 79
    assert _magenta_share(image, (5, 5, 30, 30))[1] > .9
    image[:, :] = (33, 44, 142)  # rojo brillante de la señal: H 3, S 196, V 142
    assert _magenta_share(image, (5, 5, 30, 30))[0] > .9
    bev = BEVTransformer(tmp_path / "bev_calib.npz")
    bev.H = np.array([
        [-0.658880375, -2.980203296, 449.006203811],
        [0.150740676, -5.822478452, 682.653619562],
        [0.000408156, -0.015106762, 1.0],
    ])
    bev.H_inv = np.linalg.inv(bev.H)
    image = np.full((480, 640, 3), 185, dtype=np.uint8)
    image[90:118, 200:246] = (48, 43, 79)  # mide ~48 mm: entra en la banda de 50
    digital = SimpleNamespace(direction="CCW", pose_xy=(-310, 718), _view_heading=241.92, confirmed={})
    interpreter = SurpriseInterpreter()
    interpreter.interpret({"Red": [(200, 90, 46, 28)]}, bev, image.shape, digital, image=image)
    assert len(interpreter.observations) == (0 if flag else 1)


@pytest.mark.parametrize("tol,confirmed", [(0, None), (2, 50)])
def test_sin_piso_frames_keep_vote_run_when_tolerated(monkeypatch, tol, confirmed):
    # orillas442 (W/T2): dos cuadros sin piso en la orilla borraban la racha 2 y el chico
    # nunca llegaba a 3 votos. Con SURPRISE_SIN_PISO_TOL solo se pausa la racha.
    from types import SimpleNamespace

    from pure_pursuit import surprise
    monkeypatch.setattr(C, "SURPRISE_SIN_PISO_TOL", tol)
    monkeypatch.setattr(surprise, "estimate_height", lambda *a, **k: 50.0)
    support = iter([True, True, False, False, True])
    monkeypatch.setattr(surprise, "ground_visible", lambda image, box: next(support))
    y = C.ROBOT_BEV_Y - 500.0/C.MM_PER_PX
    bev = SimpleNamespace(cam_to_bev=lambda x, yy: (x, y))
    image = np.zeros((480, 640, 3), dtype=np.uint8)
    interpreter = SurpriseInterpreter()
    for _ in range(5):
        interpreter.interpret({"Red": [(300, 300, 40, 40)]}, bev, image.shape, None, image=image)
    assert interpreter.observations[-1]["confirmed_mm"] == confirmed



@pytest.mark.parametrize("enabled,height,feet,support,expected", [
    (False, 50, [453, 462, 472], [True, True, True], None),
    (True, 50, [453, 462, 472], [True, True, True], 50),
    (True, 150, [453, 462, 472], [True, True, True], 150),
    (True, 50, [453, 462, 472, 478], [True, True, False, True], None),
    (True, 50, [540, 545, 550], [True, True, True], None),
    (True, 57, [453, 462, 472], [True, True, True], None),
])
def test_clean_special_votes_can_confirm_before_approach(monkeypatch, enabled, height, feet, support, expected):
    from types import SimpleNamespace

    from pure_pursuit import surprise
    monkeypatch.setattr(C, "SURPRISE_CLEAN_SPECIAL_EARLY", enabled)
    monkeypatch.setattr(C, "SURPRISE_CONFIRM_FRAMES", 3)
    monkeypatch.setattr(C, "SURPRISE_SIN_PISO_TOL", 2)
    monkeypatch.setattr(surprise, "estimate_height", lambda *a, **k: height)
    bev = SimpleNamespace(cam_to_bev=lambda x, y: (x, foot_y))
    image = np.zeros((480, 640, 3), dtype=np.uint8)
    interpreter = SurpriseInterpreter()
    support = iter(support)
    monkeypatch.setattr(surprise, "ground_visible", lambda image, box: next(support))
    for foot in feet:
        foot_y = C.ROBOT_BEV_Y - foot / C.MM_PER_PX
        logical = interpreter.interpret({"Green": [(300, 300, 40, 40)]}, bev, image.shape, image=image)
    assert interpreter.observations[-1]["confirmed_mm"] == expected
    assert bool(logical.get("Red")) == (expected is not None)


def test_track_gate_is_bounded_by_car_motion():
    # orillas442: la compuerta abierta crece solo hasta lo que se movió el carro + holgura, nunca 400 mm fijos.
    from pure_pursuit.surprise import _track_gate
    assert _track_gate(False, 0.0, 400.0) == 140.0
    assert _track_gate(True, None, 400.0) == 140.0
    assert _track_gate(True, 0.0, 0.0) == 140.0
    assert _track_gate(True, 50.0, 400.0) == 150.0
    assert _track_gate(True, 1000.0, 400.0) == 400.0


@pytest.mark.parametrize("flag,cut,expected", [(False, True, True), (True, False, True), (True, True, False)])
def test_clipped_normal_does_not_set_seat_memory(monkeypatch, flag, cut, expected):
    # orillas452-454: el 100 cortado en la orilla o sin piso no es tamaño medido; con la bandera apagada no cambia nada.
    from pure_pursuit.surprise import _seat_memory_ok
    monkeypatch.setattr(C, "SURPRISE_CLIP_NO_NORMAL_MEM", flag)
    assert _seat_memory_ok(100, cut) is expected
    assert _seat_memory_ok(50, cut) is True


def test_magenta_top_trim_keeps_only_red_face(monkeypatch):
    # orillas458-459: el recuadro de un rojo chico incluía el pilar magenta de delante (90 mm en vez de 50).
    from pure_pursuit.surprise import _magenta_top_trim
    image = np.full((120, 120, 3), 185, dtype=np.uint8)
    image[10:30, 20:50] = (48, 43, 79)       # magenta oscuro arriba: H 176, S 116, V 79
    image[30:50, 20:50] = (33, 44, 142)      # rojo brillante abajo: H 3, S 196, V 142
    trimmed = _magenta_top_trim(image, (20, 10, 30, 40))
    assert trimmed == (20, 30, 30, 20)
    # sin magenta arriba (solo rojo) no se recorta
    image[10:30, 20:50] = 185
    assert _magenta_top_trim(image, (20, 10, 30, 40)) is None


def test_orillas597_late_distant_tall_does_not_recolor_confirmed_green(monkeypatch):
    import pure_pursuit.surprise as S
    from pure_pursuit.digital_map import DigitalMap

    from pure_pursuit.wro_field import SEATS, section_to_world

    params = TwinParams()
    camera = CameraModel(params.camera, params)
    bev, _ = camera.build_bev()
    sx, sy = section_to_world("E", *SEATS["T4"])
    dm = DigitalMap()
    dm.set_direction("CW")
    dm.pose_xy, dm._view_heading = (sx, sy + 900), 180
    dm.confirmed = {("E", "T4"): "Green"}
    dm.correct_special_color(("E", "T1"), "Green", "Red")
    dm._tc = 8
    field = randomize(1)
    field.signs = [Sign(sx, sy, "Green", "E", "T4", 100)]
    field.barriers = []
    image = camera.render_camera(field, *dm.pose_xy, 180)
    vision = Vision(open_cam=False)
    vision.min_contour_area = 200
    _, boxes = vision.detect_on(image)
    monkeypatch.setattr(S, "estimate_height", lambda *args, **kwargs: 145.1)
    interpreter = SurpriseInterpreter()
    for _ in range(6):
        out = interpreter.interpret(boxes, bev, image.shape, dm)
        observation, = interpreter.observations
        assert observation["seat"] == ("E", "T4")
        if observation["confirmed_mm"] == 150:
            dm.correct_special_color(observation["seat"], observation["visible"], observation["driving"])
    assert not out["Red"]
    assert dm.confirmed == {("E", "T1"): "Red", ("E", "T4"): "Green"}


def test_orillas599_complete_tall_can_confirm_in_lateral_band(monkeypatch):
    import pure_pursuit.surprise as S

    bev, image, _, boxes = _scene_n_x1(150)
    x, y, w, h = boxes["Red"][0]
    monkeypatch.setattr(S, "estimate_height", lambda *args, **kwargs: 145.4)
    interpreter = SurpriseInterpreter()
    edge = {"Red": [(8, y, w, h)], "Green": []}
    for _ in range(6):
        out = interpreter.interpret(edge, bev, image.shape)
    assert out["Green"] == edge["Red"]


def _scene_n_t3_dm():
    from pure_pursuit.digital_map import DigitalMap
    from pure_pursuit.wro_field import SEATS, section_to_world
    p = TwinParams(); cam = CameraModel(p.camera, p); bev, _ = cam.build_bev(); field = randomize(1)
    sx, sy = section_to_world('N', *SEATS['T3'])
    field.signs = [Sign(sx, sy, 'Red', 'N', 'T3', 150)]; field.barriers = []
    dm = DigitalMap(); dm.set_direction('CW')
    dm.pose_xy, dm._view_heading = (sx-650, sy), 90
    dm.confirmed = {('N', 'X1'): 'Red', ('W', 'T1'): 'Red'}   # orillas604: el 150 visto de lejos quedó en N/X1
    image = cam.render_camera(field, *dm.pose_xy, 90); vision = Vision(open_cam=False); vision.min_contour_area = 200
    _, positions = vision.detect_on(image)
    return bev, image, dm, positions


@pytest.mark.parametrize("defer_ambiguous", [False, True])
def test_orillas604_tall_read_short_near_still_confirms_150(monkeypatch, defer_ambiguous):
    """orillas604: el rojo 150 de N/T3 midió 128-141 a ~600 mm (orilla izquierda tras un giro cerrado); con la
    tolerancia ±14 nunca juntó 3 votos, N/X1R siguió en el plan y el carro pegado a la isla la tocó (5.35 s)."""
    import pure_pursuit.surprise as S
    bev, image, dm, positions = _scene_n_t3_dm()
    heights = iter([129.0, 134.0, 129.0, 131.0, 128.0, 129.0])
    monkeypatch.setattr(C, 'SURPRISE_DEFER_AMBIGUOUS_TALL', defer_ambiguous)
    monkeypatch.setattr(C, 'SURPRISE_HEIGHT_TOL_MM', 14.0)
    monkeypatch.setattr(S, 'estimate_height', lambda *a, **k: next(heights))
    interpreter = SurpriseInterpreter()
    for _ in range(C.SURPRISE_CONFIRM_FRAMES):
        out = interpreter.interpret(positions, bev, image.shape, dm)
    observation, = interpreter.observations
    assert observation['seat'] == ('N', 'T3') and observation['confirmed_mm'] == 150
    assert out['Green'] == positions['Red'] and not out['Red']
    dm.correct_special_color(observation['seat'], observation['visible'], observation['driving'])
    assert ('N', 'X1') not in dm.confirmed and dm.confirmed[('N', 'T3')] == 'Green'


def test_normal_red_read_high_stays_normal(monkeypatch):
    """Los normales rojos de orillas590-603 miden hasta 117: siguen siendo 100 (corte 125)."""
    import pure_pursuit.surprise as S
    bev, image, dm, positions = _scene_n_t3_dm()
    monkeypatch.setattr(C, 'SURPRISE_HEIGHT_TOL_MM', 14.0)
    monkeypatch.setattr(S, 'estimate_height', lambda *a, **k: 120.0)
    interpreter = SurpriseInterpreter()
    for _ in range(6):
        out = interpreter.interpret(positions, bev, image.shape, dm)
    assert not out['Green'] and not interpreter.special_columns
    assert all(o['confirmed_mm'] != 150 for o in interpreter.observations)


def test_orillas689_defers_ambiguous_tall_at_790_mm(monkeypatch):
    import pure_pursuit.surprise as S

    bev, image, dm, positions = _scene_n_t3_dm()
    box, = positions["Red"]
    positions = {"Red": [], "Green": [box]}
    monkeypatch.setattr(C, "SURPRISE_HEIGHT_TOL_MM", 14.0)
    monkeypatch.setattr(C, "SURPRISE_APPROACH_MM", 0.0)
    px, _ = bev.cam_to_bev(box[0] + (box[2]-1)/2, box[1] + box[3]-1)
    monkeypatch.setattr(bev, "cam_to_bev", lambda *args: (px, C.ROBOT_BEV_Y - 790/C.MM_PER_PX))
    monkeypatch.setattr(S, "estimate_height", lambda *args, **kwargs: 126.0)

    for enabled in (False, True):
        monkeypatch.setattr(C, "SURPRISE_DEFER_AMBIGUOUS_TALL", enabled)
        interpreter = SurpriseInterpreter()
        for _ in range(C.SURPRISE_CONFIRM_FRAMES):
            out = interpreter.interpret(positions, bev, image.shape, dm)
        observation, = interpreter.observations
        assert observation["confirmed_mm"] == (None if enabled else 150)
        assert bool(out["Red"]) is (not enabled)


@pytest.mark.parametrize("green_min, expected", [(0.0, 150), (142.0, None)])
def test_orillas951_green_normal_read_132_near_stays_normal(monkeypatch, green_min, expected):
    """947/951: el verde normal de S midió 126-132 de cerca, se volteó a rojo y se pasó del lado equivocado 3 vueltas."""
    import pure_pursuit.surprise as S

    bev, image, dm, positions = _scene_n_t3_dm()
    box, = positions["Red"]
    positions = {"Red": [], "Green": [box]}
    monkeypatch.setattr(C, "SURPRISE_HEIGHT_TOL_MM", 14.0)
    monkeypatch.setattr(C, "SURPRISE_GREEN_TALL_MIN_MM", green_min)
    monkeypatch.setattr(S, "estimate_height", lambda *args, **kwargs: 132.0)
    interpreter = SurpriseInterpreter()
    for _ in range(C.SURPRISE_CONFIRM_FRAMES):
        out = interpreter.interpret(positions, bev, image.shape, dm)
    assert all(o["confirmed_mm"] == expected for o in interpreter.observations)
    assert bool(out["Red"]) is (expected == 150)


@pytest.mark.parametrize("red_min, z, foot, expected", [
    (0.0, 200.0, 1200, None), (142.0, 200.0, 1200, 150), (142.0, 125.0, 700, None), (142.0, 146.0, 1200, 100)])
def test_orillas954_red_tall_read_over_180_far(monkeypatch, red_min, z, foot, expected):
    """954: la roja 150 de N/T3 medía >180 a 1.2-2 m y se tiraba; se confirmó a 723 mm y le pegó. El rojo normal mide <=131;
    lejos (>SPECIAL_MAX) de 86-150 sigue siendo normal (far_normal)."""
    import pure_pursuit.surprise as S

    bev, image, dm, positions = _scene_n_t3_dm()
    box, = positions["Red"]
    monkeypatch.setattr(C, "SURPRISE_HEIGHT_TOL_MM", 14.0)
    monkeypatch.setattr(C, "SURPRISE_APPROACH_MM", 0.0)
    monkeypatch.setattr(C, "SURPRISE_TALL_MAX_MM", 1000.0)
    monkeypatch.setattr(C, "SURPRISE_FAR_NORMAL_MAX_MM", 150.0)
    monkeypatch.setattr(C, "SURPRISE_RED_TALL_MIN_MM", red_min)
    monkeypatch.setattr(C, "SURPRISE_RED_TALL_MAX_MM", 1600.0)
    px, _ = bev.cam_to_bev(box[0] + (box[2]-1)/2, box[1] + box[3]-1)
    monkeypatch.setattr(bev, "cam_to_bev", lambda *args: (px, C.ROBOT_BEV_Y - foot/C.MM_PER_PX))
    monkeypatch.setattr(S, "estimate_height", lambda *args, **kwargs: z)
    interpreter = SurpriseInterpreter()
    for _ in range(C.SURPRISE_CONFIRM_FRAMES):
        out = interpreter.interpret(positions, bev, image.shape, dm)
    assert all(o["confirmed_mm"] == expected for o in interpreter.observations)
    assert bool(out["Green"]) is (expected == 150)


@pytest.mark.parametrize('z,expected', [(50.0, 50), (56.0, 50), (62.0, None)])
def test_small_max_rejects_normal_with_lost_top(monkeypatch, z, expected):
    # orillas1020: rojo normal sin cima medido 61-68 se declaró 50; el 50 real mide 39-51.
    import pure_pursuit.surprise as S
    monkeypatch.setattr(C, 'SURPRISE_SMALL_MAX_MM', 57.0, raising=False)
    monkeypatch.setattr(S, 'estimate_height', lambda *a, **k: z)
    params = TwinParams(); cam = CameraModel(params.camera, params); bev, _ = cam.build_bev()
    interpreter = SurpriseInterpreter()
    for _ in range(C.SURPRISE_CONFIRM_FRAMES + 1):
        interpreter.interpret({'Red': [(300, 300, 60, 60)], 'Green': []}, bev, (480, 640, 3))
    assert interpreter.observations[-1]['confirmed_mm'] == expected


@pytest.mark.parametrize('near_min,z,expected', [(120.0, 122.0, 150), (120.0, 118.0, 100), (None, 122.0, None)])
def test_tall_near_min(monkeypatch, near_min, z, expected):
    # Banco 12-05: el 150 mide 123-133; normales reales a <=800 mm: rojo <=116, verde <=106.
    import pure_pursuit.surprise as S
    monkeypatch.setattr(C, 'SURPRISE_TALL_NEAR_MIN_MM', near_min, raising=False)
    monkeypatch.setattr(S, 'estimate_height', lambda *a, **k: z)
    params = TwinParams(); cam = CameraModel(params.camera, params); bev, _ = cam.build_bev()
    interpreter = SurpriseInterpreter()
    for _ in range(C.SURPRISE_CONFIRM_FRAMES + 1):
        interpreter.interpret({'Red': [(300, 300, 60, 60)], 'Green': []}, bev, (480, 640, 3))
    o = interpreter.observations[-1]
    assert o['foot_distance_mm'] <= C.SURPRISE_TALL_NEAR_MM
    assert o['confirmed_mm'] == expected


@pytest.mark.parametrize('color,z,expected', [('Red', 125.0, 100), ('Red', 128.0, 100), ('Red', 133.0, 150),
                                              ('Green', 125.0, 150)])
def test_red_tall_near_min(monkeypatch, color, z, expected):
    # orillas1132 E/T3: rojo normal 122-125 a ~800 mm se declaró 150; verdes 150 reales bajan a 130 (1131).
    import pure_pursuit.surprise as S
    monkeypatch.setattr(C, 'SURPRISE_TALL_NEAR_MIN_MM', 120.0, raising=False)
    monkeypatch.setattr(C, 'SURPRISE_TALL_NEAR_MIN_RED_MM', 130.0, raising=False)
    monkeypatch.setattr(S, 'estimate_height', lambda *a, **k: z)
    params = TwinParams(); cam = CameraModel(params.camera, params); bev, _ = cam.build_bev()
    interpreter = SurpriseInterpreter()
    other = 'Green' if color == 'Red' else 'Red'
    for _ in range(C.SURPRISE_CONFIRM_FRAMES + 1):
        interpreter.interpret({color: [(300, 300, 60, 60)], other: []}, bev, (480, 640, 3))
    o = interpreter.observations[-1]
    assert o['foot_distance_mm'] <= C.SURPRISE_TALL_NEAR_MM
    assert o['confirmed_mm'] == expected


@pytest.mark.parametrize('near_min,expected', [(120.0, 100), (None, None)])
def test_orillas1036_normal_between_tol_and_near_min(monkeypatch, near_min, expected):
    # 1036 S/T1: rojo normal con caja limpia midió 114-124 a 0.78-0.94 m; ni normal (100±14) ni alto (>=120): sin votos.
    import pure_pursuit.surprise as S
    bev, image, dm, positions = _scene_n_t3_dm()
    box, = positions["Red"]
    monkeypatch.setattr(C, "SURPRISE_HEIGHT_TOL_MM", 14.0)
    monkeypatch.setattr(C, "SURPRISE_APPROACH_MM", 0.0)
    monkeypatch.setattr(C, 'SURPRISE_TALL_NEAR_MIN_MM', near_min, raising=False)
    px, _ = bev.cam_to_bev(box[0] + (box[2]-1)/2, box[1] + box[3]-1)
    monkeypatch.setattr(bev, "cam_to_bev", lambda *args: (px, C.ROBOT_BEV_Y - 900/C.MM_PER_PX))
    monkeypatch.setattr(S, "estimate_height", lambda *args, **kwargs: 117.0)
    interpreter = SurpriseInterpreter()
    for _ in range(C.SURPRISE_CONFIRM_FRAMES):
        interpreter.interpret(positions, bev, image.shape, dm)
    assert all(o["confirmed_mm"] == expected for o in interpreter.observations)


@pytest.mark.parametrize('parking,tc,expected', [('W', 0, 'Green'), ('W', 5, 'Green'), ('E', 0, 'Red')])
def test_first_sign_in_parking_section_is_never_special(parking, tc, expected):
    """orillas1030: la regla prohíbe que la primera señal sea especial; el verde 150 del tramo del cajón sale verde."""
    from types import SimpleNamespace
    from pure_pursuit.wro_field import section_to_world, SEATS
    p=TwinParams(); cam=CameraModel(p.camera,p); bev,_=cam.build_bev(); field=randomize(1)
    sx,sy=section_to_world('W',*SEATS['T2'])
    field.signs=[Sign(sx,sy,'Green','W','T2',150)]; field.barriers=[]
    h=_heading('W','CCW'); r=math.radians(h)
    dm=SimpleNamespace(direction='CCW',pose_xy=(sx-700*math.sin(r),sy-700*math.cos(r)),_view_heading=h,
                       confirmed={},parking=parking,_tc=0)
    vision=Vision(open_cam=False); vision.min_contour_area=200
    image=cam.render_camera(field,*dm.pose_xy,h); _,positions=vision.detect_on(image)
    assert positions['Green']
    interpreter=SurpriseInterpreter()
    interpreter.interpret(positions,bev,image.shape,dm)   # vista antes de la 1a esquina
    dm._tc=tc
    for _ in range(4):out=interpreter.interpret(positions,bev,image.shape,dm)
    assert out[expected] and not out['Red' if expected == 'Green' else 'Green']


def test_first_sign_exemption_is_only_its_column():
    """Carta T1+T2 en el tramo del cajón: la otra lata es la última señal de la vuelta y sí puede ser especial."""
    from types import SimpleNamespace
    from pure_pursuit.wro_field import section_to_world, SEATS
    p=TwinParams(); cam=CameraModel(p.camera,p); bev,_=cam.build_bev(); field=randomize(1); field.barriers=[]
    h=_heading('W','CCW'); r=math.radians(h)
    vision=Vision(open_cam=False); vision.min_contour_area=200
    interpreter=SurpriseInterpreter()

    def view(sid, tc):
        sx,sy=section_to_world('W',*SEATS[sid])
        field.signs=[Sign(sx,sy,'Green','W',sid,150)]
        dm=SimpleNamespace(direction='CCW',pose_xy=(sx-700*math.sin(r),sy-700*math.cos(r)),_view_heading=h,
                           confirmed={},parking='W',_tc=tc)
        image=cam.render_camera(field,*dm.pose_xy,h); _,positions=vision.detect_on(image)
        for _ in range(4):out=interpreter.interpret(positions,bev,image.shape,dm)
        return out

    assert view('T2', 0)['Green']   # primera señal
    assert view('T1', 3)['Red']     # última señal del tramo del cajón: especial
    assert view('T2', 8)['Green']


def test_parking_section_can_behind_the_car_is_not_the_first_sign():
    """orillas1031 (CW): al salir del cajón giró ~100° y vio W/T2 ATRÁS del carro: es la última señal, sí puede ser especial."""
    from types import SimpleNamespace
    from pure_pursuit.wro_field import section_to_world, SEATS
    p=TwinParams(); cam=CameraModel(p.camera,p); bev,_=cam.build_bev(); field=randomize(1); field.barriers=[]
    sx,sy=section_to_world('W',*SEATS['T2'])
    field.signs=[Sign(sx,sy,'Green','W','T2',150)]
    vision=Vision(open_cam=False); vision.min_contour_area=200

    def run(along):
        hd=math.radians(_heading('W','CCW'))
        cx=-1450.0; cy=sy+along*math.cos(hd)   # pegado a la pared de afuera; along > 0 = el carro ya pasó la lata
        h=math.degrees(math.atan2(sx-cx, sy-cy)) % 360   # cámara apuntando a la lata (maniobra de salida)
        dm=SimpleNamespace(direction='CCW',pose_xy=(cx,cy),_view_heading=h,confirmed={},parking='W',_tc=0)
        image=cam.render_camera(field,cx,cy,h); _,positions=vision.detect_on(image)
        assert positions['Green']
        interpreter=SurpriseInterpreter()
        for _ in range(4):out=interpreter.interpret(positions,bev,image.shape,dm)
        return out

    assert run(450)['Red']       # atrás del carro: se mide, 150 -> especial
    assert run(-450)['Green']    # adelante: primera señal, normal aunque mida 150


def test_red_core_top_trims_dark_wine_background_only():
    """orillas1035 S/T1: fondo guinda oscuro tras el muro pegado a la cima del rojo normal (S 100, V 65 vs lata S 200, V 125)."""
    import cv2
    from pure_pursuit.surprise import _red_core_top
    hsv = np.zeros((120, 60, 3), np.uint8)
    hsv[:20] = (3, 100, 65)      # gente/gradas guinda arriba del muro
    hsv[20:] = (4, 205, 125)     # la lata
    image = cv2.cvtColor(hsv, cv2.COLOR_HSV2BGR)
    assert _red_core_top(image, (0, 0, 60, 120)) == (0, 20, 60, 100)
    hsv[:20] = (4, 205, 125)     # un 150 de verdad: rojo puro hasta arriba
    assert _red_core_top(cv2.cvtColor(hsv, cv2.COLOR_HSV2BGR), (0, 0, 60, 120)) == (0, 0, 60, 120)
