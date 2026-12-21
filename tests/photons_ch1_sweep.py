"""LANTERN CH1 ADC timing survey. Run alone, with 4000 ns pulses already running.

    zt photons_ch1_sweep --self-test
    zt photons_ch1_sweep --sweep

Only --sweep changes the volatile HIGH_DELAY request, restoring it on exit.
No pulse, DAC, normalization or campaign commands. The sampled witnesses will
appear in any running campaign. Do not change the delay concurrently.
"""
import argparse
import json
import math
import socket
import sys
import time

TARGETS = range(4300, 5501, 100)
LOSSES = ('arm_miss', 'dma_miss', 'timeout', 'no_return')


def high_delay(ns=None):
    from zpnet.processes.processes import send_command
    reply = send_command(machine='TEENSY', subsystem='PHOTONS', command='HIGH_DELAY',
                         args={} if ns is None else {'ns': ns}, retries=1, timeout_s=3)
    p = reply['payload']
    if (not reply['success'] or 'error' in p or
            p['scope'] != 'MOD_HIGH_TO_CH1_REQUEST_VOLATILE' or
            (ns is not None and p['requested_ns'] != ns)):
        raise RuntimeError(f'HIGH_DELAY: {reply}')
    return p


def fragments(stream):
    while True:
        line = stream.readline()
        if not line:
            raise ConnectionError('PUBSUB tap disconnected')
        event = json.loads(line)
        if event.get('type') != 'publish' or event['topic'] != 'PHOTONS_FRAGMENT':
            continue
        frame = event['payload']
        ph = frame['photons']
        pd, race = ph['pd_out'], ph['race']
        if (pd['acquisition'] != 'HIGH1_QT1_CH1_DMA' or pd['adc_bits'] != 12 or
                ph['fragment_period_ns'] != 1_000_000_000 or race['pulse_ns'] != 4000 or
                race['pulse_changes_this_fragment']):
            raise RuntimeError('Expected CH1 DMA, 1-second fragments and unchanged 4000 ns MOD')
        yield frame['sequence'], pd


def point(ns, rows, previous):
    # Counter deltas start at the last cut *before* the first matching fragment.
    deadline = time.monotonic() + 10
    group = []
    while len(group) < 3:
        seq, pd = next(rows)
        if time.monotonic() > deadline:
            raise TimeoutError(f'Waiting for {ns} ns fragments')
        if seq != previous[0] + 1:
            raise RuntimeError('Fragment discontinuity')
        if pd['high_delay_target_ns'] == ns:
            if not group:
                baseline = previous[1]
            group.append(pd)
        elif group or pd['high_delay_target_ns'] != previous[1]['high_delay_target_ns']:
            raise RuntimeError('Unexpected concurrent HIGH_DELAY change')
        previous = seq, pd

    def mean(total, count):
        n = sum(p[count] for p in group)
        return (sum(p[total] for p in group) * 3300 / (4095*n) if n else None), n

    high, nh = mean('high_sum_counts', 'sample_count')
    low, nl = mean('low_sum_counts', 'low_sample_count')
    # A broad high mean with low scatter is more useful than a ringing peak.
    sd = None
    if nh >= 2:
        total = sum(p['high_sum_counts'] for p in group)
        squares = sum(p['high_sum_squares_counts'] for p in group)
        sd = 3300 / 4095 * math.sqrt((nh * squares - total**2) / (nh * (nh - 1)))
    gap = high - low if high is not None and low is not None else None
    misses = [(pd[k] - baseline[k]) & 0xffffffff for k in
              (f'high_{name}_total' for name in LOSSES)]
    return previous, (high, low, gap, sd), (nh, nl, *misses)


def sweep(rows, command, targets=TARGETS):
    state = command()
    saved = state['requested_ns']
    previous = next(rows)
    if saved != state['applied_ns'] or previous[1]['high_delay_target_ns'] != saved:
        raise RuntimeError('Pending or mismatched HIGH_DELAY; retry after a complete fragment')
    print(f'Previous request: tc photons high_delay ns={saved}')
    print('GNSS ns after MOD (request, NOT aperture); nominal mV pooled over 3 fragments per row.')
    print('   ns     HIGH      LOW      H-L     H_SD    N_H    N_L    ARM    DMA   TOUT  NORET', flush=True)
    try:
        for ns in targets:
            command(ns)
            previous, levels, counts = point(ns, rows, previous)
            print(f'{ns:5}' + ''.join('      ---' if v is None else f'{v:9.3f}' for v in levels)
                  + ''.join(f'{v:7}' for v in counts), flush=True)
    finally:
        try:
            result = command(saved)
        except Exception as e:
            raise RuntimeError(f'Restore unconfirmed! Check: tc photons high_delay ns={saved}') from e
        print(f"Restore requested: {saved} ns ({result['status']})", flush=True)


def self_test():
    import contextlib
    import io

    def row(i, ns):
        pd = dict(high_delay_target_ns=ns, sample_count=i, low_sample_count=2,
                  high_sum_counts=i*400, high_sum_squares_counts=i*400**2, low_sum_counts=500, adc_bits=12,
                  acquisition='HIGH1_QT1_CH1_DMA', **{f'high_{k}_total': i for k in LOSSES})
        ph = dict(pd_out=pd, fragment_period_ns=1_000_000_000,
                  race=dict(pulse_ns=4000, pulse_changes_this_fragment=0))
        return json.dumps(dict(type='publish', topic='PHOTONS_FRAGMENT',
                               payload=dict(sequence=i, photons=ph))) + '\n'

    data = row(1, 5100) + row(2, 5100) + ''.join(row(i, 4300) for i in (3, 4, 5))
    calls = []

    def command(ns=None):
        calls.append(ns)
        return dict(requested_ns=5100, applied_ns=5100, status='TEST')

    output = io.StringIO()
    with contextlib.redirect_stdout(output):
        try:
            sweep(fragments(io.StringIO(data + row(7, 4400))), command, [4300, 4400])
        except RuntimeError as e:
            assert 'discontinuity' in str(e)
        else:
            raise AssertionError('accepted broken sequence')
    assert output.getvalue().splitlines()[3].split() == '4300 322.344 201.465 120.879 0.000 12 6 3 3 3 3'.split()
    assert calls == [None, 4300, 4400, 5100]
    print('PASS: synthetic CH1 phases, counts, gap and restore after interrupted sequence')


def main(argv):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument('--sweep', action='store_true')
    mode.add_argument('--self-test', action='store_true')
    args = parser.parse_args(argv[1:])
    if args.self_test:
        self_test()
    elif args.sweep:
        try:
            with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as sock:
                sock.settimeout(5)
                sock.connect('/tmp/zpnet_pubsub_tap.sock')
                sock.sendall(b'{"type":"set_topics","topics":["PHOTONS_FRAGMENT"]}\n')
                with sock.makefile('rb') as stream:
                    sweep(fragments(stream), high_delay)
        except KeyboardInterrupt:
            return 130
        except (OSError, RuntimeError, KeyError, ValueError) as e:
            print(f'ERROR: {e}')
            return 1
    else:
        parser.print_help()
    return 0


if __name__ == '__main__':
    raise SystemExit(main(sys.argv))
