import sqlite3

from slam_experiment_gui.db_analyzer import analyze_database


def test_analyze_database_reports_maps_and_cross_map_closure(tmp_path):
    path = tmp_path / "map.db"
    connection = sqlite3.connect(path)
    connection.executescript(
        """
        CREATE TABLE Node(id INTEGER, map_id INTEGER, stamp REAL);
        CREATE TABLE Link(from_id INTEGER, to_id INTEGER, type INTEGER);
        INSERT INTO Node VALUES(1, 0, 10.0);
        INSERT INTO Node VALUES(2, 0, 11.0);
        INSERT INTO Node VALUES(3, 1, 13.0);
        INSERT INTO Link VALUES(1, 2, 0);
        INSERT INTO Link VALUES(2, 3, 1);
        INSERT INTO Link VALUES(3, 2, 1);
        """
    )
    connection.commit()
    connection.close()

    result = analyze_database(path)

    assert result["node_count"] == 3
    assert result["map_count"] == 2
    assert result["reset_count"] == 1
    assert result["cross_map_links"] == [
        {"left_map": 0, "right_map": 1, "type": "global_closure"}
    ]
