from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package='washbot_sight',
            executable='synthetic_geometry_source',
            name='synthetic_geometry_source',
            output='screen',
        ),
        Node(
            package='washbot_sight',
            executable='vehicle_polygon_extractor',
            name='vehicle_polygon_extractor',
            output='screen',
            parameters=[{
                'mask_topic': '/washbot/perception/test/vehicle_mask',
                'aligned_depth_topic': '/washbot/perception/test/aligned_depth',
                'camera_info_topic': '/washbot/perception/test/camera_info',
                'output_topic': '/washbot/perception/vehicle_polygon_camera',
                'vehicle_class_ids': [1],
                'min_component_area_px': 100,
                'min_contour_area_px': 100.0,
                'contour_epsilon_px': 1.0,
                'preprocess_mode': 'stretch',
                'depth_aligned_to_rgb': True,
                'depth_window_radius_px': 1,
                'min_depth_window_samples': 3,
                'sample_stride_px': 2,
                'min_valid_depth_ratio': 0.5,
                'min_metric_points': 30,
                'outlier_grid_cell_m': 0.25,
                'min_grid_neighbors': 2,
                'hull_epsilon_m': 0.01,
                'min_polygon_area_m2': 8.5,
                'max_polygon_area_m2': 10.5,
                'ground_plane_configured': True,
                'ground_plane_normal_xyz': [0.0, 0.0, 1.0],
                'ground_plane_offset_m': -10.0,
                'ground_axis_hint_xyz': [1.0, 0.0, 0.0],
            }],
        ),
    ])
