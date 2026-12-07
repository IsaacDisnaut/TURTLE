import pytest

from turtlebot3_reactive_nav.semantic_map import SemanticMap


def make_map(**kw):
    args = dict(merge_radius=0.35, min_observations=3, max_misses=3,
                dynamic_classes=('person',), dynamic_ttl=2.0, tentative_ttl=5.0,
                position_alpha=0.5)
    args.update(kw)
    return SemanticMap(**args)


def test_object_confirmed_after_min_observations():
    m = make_map()
    for i in range(2):
        m.observe('bottle', 0.7, 1.0, 2.0, 0.07, now=i * 0.2)
    assert m.confirmed() == []                      # 2 sightings: not on the map yet
    m.observe('bottle', 0.7, 1.0, 2.0, 0.07, now=0.4)
    (obj,) = m.confirmed()
    assert obj.label == 'bottle'
    assert (obj.x, obj.y) == pytest.approx((1.0, 2.0))


def test_sightings_merge_and_average_position():
    m = make_map()
    m.observe('chair', 0.6, 1.0, 0.0, 0.4, now=0.0)
    m.observe('chair', 0.6, 1.2, 0.0, 0.4, now=0.2)
    assert len(m.objects) == 1
    assert next(iter(m.objects.values())).x == pytest.approx(1.1)


def test_far_sightings_are_separate_objects():
    m = make_map()
    m.observe('bottle', 0.7, 1.0, 0.0, 0.07, now=0.0)
    m.observe('chair', 0.7, 2.0, 0.0, 0.4, now=0.0)
    assert len(m.objects) == 2


def test_label_is_score_weighted_vote():
    m = make_map()
    for _ in range(3):
        m.observe('bottle', 0.8, 1.0, 0.0, 0.07, now=0.0)
    m.observe('vase', 0.4, 1.0, 0.0, 0.07, now=0.1)          # one confused YOLO frame
    (obj,) = m.confirmed()
    assert obj.label == 'bottle'
    assert obj.confidence == pytest.approx(2.4 / 2.8)


def test_walls_and_unknown_are_not_stored():
    m = make_map()
    assert m.observe('wall', 0.0, 1.0, 0.0, 2.0, now=0.0) is None
    assert m.observe('unknown', 0.0, 1.0, 0.0, 0.1, now=0.0) is None
    assert m.objects == {}


def test_object_removed_when_lidar_sees_through_it():
    m = make_map()
    obj = None
    for _ in range(3):
        obj = m.observe('bottle', 0.7, 1.0, 0.0, 0.07, now=0.0)
    assert not m.check(obj.id, seen_through=True)
    assert not m.check(obj.id, seen_through=False)          # still there: misses reset
    assert not m.check(obj.id, seen_through=True)
    assert not m.check(obj.id, seen_through=True)
    assert m.check(obj.id, seen_through=True)               # 3 misses in a row
    assert m.objects == {}


def test_people_expire_static_objects_stay():
    m = make_map()
    for _ in range(3):
        m.observe('person', 0.9, 1.0, 0.0, 0.3, now=0.0)
        m.observe('bottle', 0.7, 3.0, 0.0, 0.07, now=0.0)
    assert {o.label for o in m.confirmed()} == {'person', 'bottle'}
    m.expire(now=10.0)
    assert {o.label for o in m.confirmed()} == {'bottle'}


def test_unconfirmed_objects_expire():
    m = make_map()
    m.observe('bottle', 0.7, 1.0, 0.0, 0.07, now=0.0)       # one stray sighting
    m.expire(now=6.0)
    assert m.objects == {}


def test_save_and_load_round_trip():
    m = make_map()
    for _ in range(3):
        m.observe('bottle', 0.7, 1.0, 2.0, 0.07, now=0.0)
        m.observe('person', 0.9, 0.0, 0.0, 0.3, now=0.0)
    saved = m.to_list()
    m2 = make_map()
    m2.load(saved)
    (obj,) = m2.confirmed()                                 # people are not reloaded
    assert (obj.label, obj.x, obj.y) == ('bottle', 1.0, 2.0)
    new = m2.observe('chair', 0.5, 5.0, 5.0, 0.4, now=1.0)
    assert new.id not in {d['id'] for d in saved}           # ids keep counting up


# --------------------------------------------------------------------- mask
def test_parse_class_values():
    from turtlebot3_reactive_nav.semantic_map import parse_class_values
    assert parse_class_values(['person:0.4', 'teddy bear:0.2']) == {
        'person': 0.4, 'teddy bear': 0.2}


def test_mask_lethal_core_and_falloff():
    import numpy as np
    from turtlebot3_reactive_nav.semantic_map import rasterize_mask
    res = 0.05
    ox, oy, w, h, data = rasterize_mask([(1.0, 2.0, 0.2)], res, falloff=0.3)
    grid = data.reshape(h, w)

    def at(x, y):
        return grid[int((y - oy) / res), int((x - ox) / res)]
    assert at(1.0, 2.0) == 100                     # object centre
    assert at(1.17, 2.0) == 100                    # inside the lethal radius
    assert 1 <= at(1.35, 2.0) < 100                # falloff band
    assert at(1.53, 2.0) == 0                      # beyond lethal + falloff (1.5)
    assert grid.min() >= 0 and grid.dtype == np.int8


def test_mask_empty_is_one_free_cell():
    from turtlebot3_reactive_nav.semantic_map import rasterize_mask
    _, _, w, h, data = rasterize_mask([])
    assert (w, h) == (1, 1) and data.tolist() == [0]


def test_mask_drawn_into_map_grid():
    from turtlebot3_reactive_nav.semantic_map import rasterize_mask
    # map 6 x 6 m from (-1, -1): the mask must have exactly the map's geometry
    ox, oy, w, h, data = rasterize_mask([(2.0, 2.0, 0.2), (9.0, 9.0, 0.2)], 0.05, 0.3,
                                        grid=(-1.0, -1.0, 120, 120))
    assert (ox, oy, w, h) == (-1.0, -1.0, 120, 120)
    grid = data.reshape(h, w)
    assert grid[int((2.0 + 1) / 0.05), int((2.0 + 1) / 0.05)] == 100
    assert grid[0, 0] == 0                     # (9, 9) is off the map: ignored, no crash
