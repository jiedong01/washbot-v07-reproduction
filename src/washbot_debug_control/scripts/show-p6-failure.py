#!/usr/bin/env python3
"""Display recorded evidence for the latest failed menu 2 session."""
import argparse
import json
from pathlib import Path


def read_json(path):
    try:
        return json.loads(path.read_text(encoding='utf-8'))
    except (OSError, ValueError):
        return {}


def rows(path):
    try:
        with path.open(encoding='utf-8', errors='replace') as stream:
            for line in stream:
                try:
                    row = json.loads(line)
                except ValueError:
                    continue
                if isinstance(row, dict):
                    yield row
    except OSError:
        return


def latest_failure(debug_sessions, *, include_recoveries=False):
    def modified(directory):
        stamps = []
        for path in (directory / 'session.json', directory / 'logs/manual-p6.log'):
            try:
                stamps.append(path.stat().st_mtime_ns)
            except OSError:
                continue
        return max(stamps, default=0)

    for directory in sorted(debug_sessions.glob('*_modemanual_*'), key=modified, reverse=True):
        manifest = read_json(directory / 'session.json')
        log = directory / 'logs' / 'manual-p6.log'
        failures, transport, stops, recoveries = [], [], [], []
        web_liveness = None
        for row in rows(log):
            if isinstance(row.get('web_liveness'), dict):
                web_liveness = row['web_liveness']
            if row.get('event') in ('failure', 'feedback_failure') and row.get('error_code'):
                failures.append(row)
            if row.get('event') == 'input_recovery':
                recoveries.append(row)
            if row.get('event') == 'stop_result':
                stops.append(row)
            diagnostic = row.get('diagnostic', {})
            if diagnostic.get('name') == 'washbot_p6/stop_transport':
                transport.append(diagnostic)
        failure = manifest.get('failure_reason')
        if (failure or failures or (include_recoveries and recoveries)
                or any(row.get('error_code') == 'stop_unconfirmed' for row in stops)):
            failures.sort(key=lambda row: row.get('monotonic_ns', 0))
            first_failure = next(iter(failures), None)
            if first_failure is None:
                first_failure = next((row for row in stops if row.get('error_code') == 'stop_unconfirmed'), None)
            identities = {(str(row['boot_id']), str(row['p6_session_id']), str(row['request_id']))
                          for row in stops if row.get('request_id')}
            if identities:
                transport = [row for row in transport if (
                    tuple(row['values'].get(key) for key in ('boot_id', 'session_id', 'request_id')) in identities
                    or row['values'].get('stage') == 'dropped')]
            latest_stop = stops[-1] if stops else {}
            stop_detail = (latest_stop.get('failure_detail') or {}).get('stop') or {}
            stages = stop_detail.get('stages') or {}
            checks = [check for check in manifest.get('readiness_results', ())
                      if check.get('name') == 'manual_stop']
            if checks:
                confirmed = (checks[-1].get('status') == 'PASS'
                             and checks[-1].get('reason') == 'MCU_REPORTED_STOP')
            else:
                confirmed = (latest_stop.get('stop_confirmed') is True
                             and not latest_stop.get('error_code'))
            state = manifest.get('state')
            cleanup = ('CLEANED' if state == 'CLEANED' else
                       'FAILED' if (failure or {}).get('code') == 'CLEANUP_FAILED' else
                       'UNKNOWN')
            return {'session_id': directory.name, 'log': str(log), 'session_result': manifest.get('result'),
                    'session_failure': failure, 'first_failure': first_failure,
                    'resource_cleanup': cleanup,
                    'web_liveness': web_liveness,
                    'input_recoveries': recoveries[-16:],
                    'motion_stop': {
                        'confirmation': 'CONFIRMED' if confirmed else 'UNCONFIRMED',
                        'udp_send': stages.get('udp_send', 'UNKNOWN'),
                        'mcu_response': stages.get('mcu_accepted', 'UNKNOWN'),
                        'mcu_stopped_event': stages.get('matching_mcu_stopped', 'UNKNOWN'),
                        'owner_release': stop_detail.get('release_result', 'UNKNOWN'),
                    },
                    'failures': failures[:16], 'stop_results': stops, 'stop_transport': transport[-32:]}
    return None


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('debug_sessions', type=Path, nargs='?', default=Path('debug_sessions'))
    parser.add_argument('--include-recoveries', action='store_true',
                        help='include sessions with recoverable input timeout events')
    args = parser.parse_args()
    result = latest_failure(args.debug_sessions, include_recoveries=args.include_recoveries)
    if result is None:
        parser.exit(1, 'No failed menu 2 session found.\n')
    print(json.dumps(result, ensure_ascii=False, indent=2))


if __name__ == '__main__':
    main()
