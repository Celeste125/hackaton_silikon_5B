"""Reading the real parameter files the way ROS reads them.

The last three tests open ``nav2_params.yaml`` and
``slam_toolbox_params.yaml`` themselves. That is deliberate: the page's whole
parameter panel is these files, and a change to one of them that the fake
cannot host would otherwise only show up as an empty panel in front of an
audience.
"""

from pathlib import Path

import pytest

from imdl_fake_robot.params import (
    declarable, flatten_params, parse_param_document, split_node_name,
)

WORKSPACE = Path(__file__).resolve().parents[3]
NAV2 = WORKSPACE / 'src/imdl_autonomy/config/nav2_params.yaml'
SLAM = WORKSPACE / 'src/slam/config/slam_toolbox_params.yaml'


def test_a_nested_map_flattens_to_dotted_names():
    """ROS has no nested parameters -- GridBased.plugin is the name."""
    assert flatten_params({
        'GridBased': {'plugin': 'a/B', 'smoother': {'w_smooth': 0.3}},
        'tolerance': 0.04,
    }) == {
        'GridBased.plugin': 'a/B',
        'GridBased.smoother.w_smooth': 0.3,
        'tolerance': 0.04,
    }


def test_a_plain_node_block_is_read():
    assert parse_param_document({
        'amcl': {'ros__parameters': {'max_particles': 2000}},
    }) == {'/amcl': {'max_particles': 2000}}


def test_a_namespaced_node_keeps_its_namespace():
    """Nav2 writes the costmaps as namespace/node, and the node really is
    called /local_costmap/local_costmap."""
    assert parse_param_document({
        'local_costmap': {
            'local_costmap': {'ros__parameters': {'width': 2}},
        },
    }) == {'/local_costmap/local_costmap': {'width': 2}}


def test_an_empty_parameter_block_is_a_node_with_no_parameters():
    assert parse_param_document({'x': {'ros__parameters': None}}) == {'/x': {}}


def test_something_that_is_not_a_node_is_skipped():
    assert parse_param_document({'a_comment_key': 'not a mapping'}) == {}


def test_a_node_name_splits_into_namespace_and_name():
    assert split_node_name('/amcl') == ('/', 'amcl')
    assert split_node_name('/local_costmap/local_costmap') == (
        '/local_costmap', 'local_costmap')


@pytest.mark.parametrize('value', [
    True, 0, 1.5, 'text', [1, 2], [1.0, 2.0], ['a', 'b'], [True, False],
    [1, 2.5],   # int and float together is still a double array
])
def test_rclpy_can_type_these(value):
    assert declarable(value)


@pytest.mark.parametrize('value', [
    None,       # no type at all
    [],         # no element to infer from
    ['a', 1],   # a mixed array is not a ROS array
    {'a': 1},   # a map is not a parameter
])
def test_rclpy_cannot_type_these(value):
    """Each of these appears in real parameter files, and each would take the
    fake down on startup if it were handed to declare_parameter."""
    assert not declarable(value)


@pytest.mark.skipif(not NAV2.exists(), reason='nav2_params.yaml not found')
def test_the_real_nav2_file_yields_the_servers_the_page_shows():
    from imdl_fake_robot.params import load_param_file
    nodes = load_param_file(str(NAV2))
    assert {'/amcl', '/bt_navigator', '/controller_server',
            '/planner_server', '/map_server', '/velocity_smoother',
            '/global_costmap/global_costmap',
            '/local_costmap/local_costmap'} <= set(nodes)
    assert nodes['/planner_server']['GridBased.plugin'] == (
        'nav2_smac_planner/SmacPlanner2D')


@pytest.mark.skipif(not SLAM.exists(), reason='slam params not found')
def test_the_real_slam_file_yields_slam_toolbox():
    from imdl_fake_robot.params import load_param_file
    nodes = load_param_file(str(SLAM))
    assert '/slam_toolbox' in nodes
    assert nodes['/slam_toolbox']['resolution'] == 0.05


@pytest.mark.skipif(not NAV2.exists(), reason='nav2_params.yaml not found')
def test_every_parameter_in_the_real_files_can_be_served():
    """Anything undeclarable is held as a JSON string instead of taking the
    stack down, so this is a warning, not a failure -- but it should be a
    short list, and a long one means the files grew a shape worth handling."""
    from imdl_fake_robot.params import load_param_file
    undeclarable = [
        f'{node}:{key}={value!r}'
        for path in (NAV2, SLAM) if path.exists()
        for node, values in load_param_file(str(path)).items()
        for key, value in values.items()
        if not declarable(value)
    ]
    assert len(undeclarable) <= 4, undeclarable
