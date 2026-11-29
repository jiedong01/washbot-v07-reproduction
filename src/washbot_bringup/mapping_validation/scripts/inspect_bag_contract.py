#!/usr/bin/env python3

"""Inspect rosbag2 metadata without replaying or modifying the bag."""

import argparse
import json
from pathlib import Path
import sys

import yaml


REQUIRED_TOPICS = {
    '/scan': 'sensor_msgs/msg/LaserScan',
    '/tf': 'tf2_msgs/msg/TFMessage',
    '/tf_static': 'tf2_msgs/msg/TFMessage',
}
ODOM_TOPICS = ('/wheel/odom', '/odom')


def metadata_path(value):
    """Resolve a bag directory or metadata path."""
    path = Path(value).expanduser().resolve()
    if path.is_dir():
        path = path / 'metadata.yaml'
    return path


def inspect(path):
    """Return the bag contract report for one metadata file."""
    failures = []
    if not path.is_file():
        return {
            'status': 'FAIL',
            'metadata': str(path),
            'failures': ['metadata.yaml does not exist'],
        }
    try:
        raw = yaml.safe_load(path.read_text(encoding='utf-8'))
        info = raw['rosbag2_bagfile_information']
        entries = info['topics_with_message_count']
    except (OSError, KeyError, TypeError, yaml.YAMLError) as error:
        return {
            'status': 'FAIL',
            'metadata': str(path),
            'failures': [f'invalid rosbag2 metadata: {error}'],
        }

    topics = {}
    for entry in entries:
        topic = entry.get('topic_metadata', {})
        name = topic.get('name')
        if name:
            topics[name] = {
                'type': topic.get('type', ''),
                'count': int(entry.get('message_count', 0)),
            }

    for name, expected_type in REQUIRED_TOPICS.items():
        actual = topics.get(name)
        if actual is None:
            failures.append(f'missing required topic {name}')
        elif actual['type'] != expected_type:
            failures.append(
                f'{name} type is {actual["type"]}, expected {expected_type}'
            )
        elif actual['count'] <= 0:
            failures.append(f'{name} has no messages')

    odom_source = next(
        (
            name for name in ODOM_TOPICS
            if name in topics
            and topics[name]['type'] == 'nav_msgs/msg/Odometry'
            and topics[name]['count'] > 0
        ),
        '',
    )
    if not odom_source:
        failures.append('missing non-empty /wheel/odom or /odom')

    missing_files = []
    for item in info.get('relative_file_paths', []):
        candidate = path.parent / item
        if not candidate.is_file():
            missing_files.append(str(candidate))
    if missing_files:
        failures.append(
            'missing bag storage files: ' + ', '.join(missing_files)
        )

    return {
        'status': 'PASS_STATIC' if not failures else 'FAIL',
        'metadata': str(path),
        'storage_identifier': info.get('storage_identifier', ''),
        'message_count': int(info.get('message_count', 0)),
        'duration_ns': int(info.get('duration', {}).get('nanoseconds', 0)),
        'topics': topics,
        'odom_replay_source': odom_source,
        'safe_replay_topics': ['/scan', odom_source] if odom_source else [],
        'recorded_tf_is_not_replayed': True,
        'failures': failures,
    }


def parse_args():
    """Parse command-line arguments."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('bag')
    parser.add_argument('--print-source', action='store_true')
    return parser.parse_args()


def main():
    """Inspect and print one report."""
    args = parse_args()
    report = inspect(metadata_path(args.bag))
    if args.print_source:
        print(report.get('odom_replay_source', ''))
    else:
        print(json.dumps(report, ensure_ascii=False, indent=2, sort_keys=True))
    return 0 if report['status'] == 'PASS_STATIC' else 2


if __name__ == '__main__':
    sys.exit(main())
