"""Read-only chrony startup readiness; never changes a system or device clock."""
import os
import subprocess


def status(command='/usr/bin/chronyc', socket_path=None):
    """Require native chrony synchronisation with a selected network source.

    ``waitsync`` is a chronyc monitoring command. A single try lets the service
    publish waiting status and handle shutdown between checks. Remaining bounded
    slew is diagnostic: waiting for it to finish would delay ordinary PTP
    restarts after the initial network update has already corrected startup time.
    """
    prefix = [command, '-n']
    if socket_path:
        prefix += ['-h', socket_path]
    environment = dict(os.environ, LC_ALL='C')
    report = dict(ready=False, reason='chrony_unavailable')
    try:
        tracking = subprocess.run(prefix + ['tracking'], capture_output=True,
                                  text=True, timeout=3, env=environment)
        if tracking.returncode:
            report['detail'] = (tracking.stderr or tracking.stdout).strip()
            return report
        fields = {}
        for line in tracking.stdout.splitlines():
            if ':' in line:
                key, value = line.split(':', 1)
                fields[key.strip()] = value.strip()
        report.update(reference_id=fields.get('Reference ID'),
                      stratum=fields.get('Stratum'),
                      system_time=fields.get('System time'),
                      leap_status=fields.get('Leap status'))
        sources = subprocess.run(prefix + ['sources'], capture_output=True,
                                 text=True, timeout=3, env=environment)
        selected = [line.split()[1] for line in sources.stdout.splitlines()
                    if line.startswith(('^* ', '=* '))]
        report['selected_ntp_source'] = selected[0] if selected else None
        reference = (fields.get('Reference ID') or '').split(' ', 1)[0].upper()
        real_ntp = (sources.returncode == 0 and bool(selected) and
                    reference not in ('', '00000000') and not reference.startswith('7F7F'))
        check = subprocess.run(prefix + ['waitsync', '1'],
                               capture_output=True, text=True, timeout=3,
                               env=environment)
        synchronised = fields.get('Leap status') in ('Normal', 'Insert second', 'Delete second')
        report['ready'] = check.returncode == 0 and real_ntp and synchronised
        report['reason'] = ('host_clock_ready' if report['ready'] else
                            'host_clock_unsynchronised' if not synchronised else
                            'host_clock_no_selected_ntp' if not real_ntp else
                            'host_clock_waiting_sync')
        report['detail'] = (check.stdout or check.stderr).strip()
    except (OSError, subprocess.TimeoutExpired) as error:
        report['detail'] = str(error)
    return report
