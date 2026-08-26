import sqlite3

import numpy as np

from slam_experiment_gui.horizontal_alignment import (
    Cloud,
    create_submap_database,
    discover_submaps,
    fit_horizontal_rotation,
    horizontal_output_stem,
    read_cloud,
    select_submaps,
    transform_cloud,
    write_cloud,
)


def pose(x, y, z):
    return np.asarray(
        [1, 0, 0, x, 0, 1, 0, y, 0, 0, 1, z], dtype="<f4"
    ).tobytes()


def create_database(path):
    connection = sqlite3.connect(path)
    connection.executescript(
        """
        CREATE TABLE Node(id INTEGER PRIMARY KEY, map_id INTEGER, pose BLOB);
        CREATE TABLE Data(id INTEGER PRIMARY KEY, image BLOB);
        CREATE TABLE Feature(node_id INTEGER, word_id INTEGER);
        CREATE TABLE GlobalDescriptor(node_id INTEGER, type INTEGER);
        CREATE TABLE Statistics(id INTEGER, data BLOB);
        CREATE TABLE Link(from_id INTEGER, to_id INTEGER, type INTEGER);
        CREATE TABLE Admin(opt_cloud BLOB, opt_poses BLOB);
        CREATE TABLE Info(last_sign_added INTEGER);
        """
    )
    connection.executemany(
        "INSERT INTO Node(id,map_id,pose) VALUES(?,?,?)",
        [
            (1, 0, pose(0, 0, 0)),
            (2, 0, pose(1, 0, 0)),
            (3, 1, pose(1, 0, 0)),
        ],
    )
    connection.executemany("INSERT INTO Data(id) VALUES(?)", [(1,), (2,), (3,)])
    connection.executemany(
        "INSERT INTO Feature(node_id,word_id) VALUES(?,?)",
        [(1, 10), (2, 11), (3, 12)],
    )
    connection.executemany(
        "INSERT INTO Statistics(id) VALUES(?)", [(1,), (2,), (3,)]
    )
    connection.executemany(
        "INSERT INTO Link(from_id,to_id,type) VALUES(?,?,0)",
        [(1, 2), (2, 3)],
    )
    connection.execute("INSERT INTO Admin VALUES(?,?)", (b"cloud", b"poses"))
    connection.execute("INSERT INTO Info VALUES(3)")
    connection.commit()
    connection.close()


def test_discover_and_select_submaps_drops_reset_only_map(tmp_path):
    database = tmp_path / "rtabmap.db"
    create_database(database)

    submaps = discover_submaps(database)

    assert [(item.map_id, item.node_count) for item in submaps] == [(0, 2), (1, 1)]
    assert submaps[0].first_position.tolist() == [0.0, 0.0, 0.0]
    assert submaps[0].last_position.tolist() == [1.0, 0.0, 0.0]
    assert [item.map_id for item in select_submaps(submaps)] == [0]


def test_create_submap_database_preserves_only_requested_map(tmp_path):
    source = tmp_path / "source.db"
    target = tmp_path / "map1.db"
    create_database(source)

    create_submap_database(source, target, map_id=1)

    connection = sqlite3.connect(target)
    assert connection.execute("SELECT id,map_id FROM Node").fetchall() == [(3, 1)]
    assert connection.execute("SELECT id FROM Data").fetchall() == [(3,)]
    assert connection.execute("SELECT node_id FROM Feature").fetchall() == [(3,)]
    assert connection.execute("SELECT count(*) FROM Link").fetchone()[0] == 0
    assert connection.execute("SELECT opt_cloud,opt_poses FROM Admin").fetchone() == (
        None,
        None,
    )
    assert connection.execute("SELECT last_sign_added FROM Info").fetchone()[0] == 3
    assert connection.execute("PRAGMA quick_check").fetchone()[0] == "ok"
    connection.close()


def test_plane_rotation_and_ply_round_trip(tmp_path):
    x, y = np.meshgrid(np.linspace(-2, 2, 9), np.linspace(-1, 3, 11))
    xyz = np.column_stack([x.ravel(), y.ravel(), 0.4 * x.ravel() - 0.2 * y.ravel() + 1])
    expected_normal = np.array([-0.4, 0.2, 1.0])
    expected_normal /= np.linalg.norm(expected_normal)
    cloud = Cloud(
        xyz=xyz,
        rgb=np.tile(np.array([[10, 20, 30]], dtype=np.uint8), (len(xyz), 1)),
        normals=np.tile(expected_normal, (len(xyz), 1)),
        curvature=np.zeros(len(xyz)),
    )

    rotation, diagnostics = fit_horizontal_rotation(cloud.xyz)
    aligned = transform_cloud(cloud, rotation, np.array([1.0, 2.0, 3.0]))
    path = tmp_path / "aligned.ply"
    write_cloud(path, aligned)
    loaded = read_cloud(path)

    assert diagnostics["tilt_deg"] > 0
    assert np.allclose(rotation @ rotation.T, np.eye(3), atol=1e-10)
    assert np.isclose(np.linalg.det(rotation), 1.0)
    assert np.ptp(aligned.xyz[:, 2]) < 1e-10
    assert np.allclose(aligned.normals, [0, 0, 1], atol=1e-10)
    assert np.allclose(loaded.xyz, aligned.xyz, atol=1e-6)
    assert np.array_equal(loaded.rgb, aligned.rgb)


def test_horizontal_output_stem_is_stable():
    assert (
        horizontal_output_stem(4, 0.03, 5.0)
        == "horizontal_opt3_d4_v0p030_r5p000"
    )
