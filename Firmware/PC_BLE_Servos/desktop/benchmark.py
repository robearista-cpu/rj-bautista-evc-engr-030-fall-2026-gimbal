"""Repeatable Tk rendering benchmark. Demo only: never opens a hardware link."""
import cProfile
import json
from pathlib import Path
import statistics
import sys
import time


def benchmark(app, report, seconds=8, profile=False):
    assert app.is_demo
    app.root.geometry('1280x830')
    app.link.mode = 1
    app.link.tick_original = app.link.tick
    last_sample = -1e9
    last_heartbeat = None
    started = None
    samples = {'render_ms': [], 'full_draw_ms': [], 'heartbeat_ms': []}
    presents = []
    profiler = cProfile.Profile()

    def telemetry():
        nonlocal last_sample
        now = time.perf_counter()
        if now-last_sample >= .1:
            last_sample = now
            app.link.tick_original()
    app.link.tick = telemetry

    def timed(owner, name, key):
        original = getattr(owner, name)
        def call(*args, **kwargs):
            begin = time.perf_counter()
            result = original(*args, **kwargs)
            if started is not None:
                samples[key].append((time.perf_counter()-begin)*1000)
            return result
        setattr(owner, name, call)
    timed(app, 'render', 'render_ms')
    timed(app.canvas, 'draw', 'full_draw_ms')
    original_blit = app.canvas.blit
    def present(*args, **kwargs):
        result = original_blit(*args, **kwargs)
        if started is not None:
            presents.append(time.perf_counter())
        return result
    app.canvas.blit = present

    def heartbeat():
        nonlocal last_heartbeat
        now = time.perf_counter()
        if started is not None and last_heartbeat is not None:
            samples['heartbeat_ms'].append((now-last_heartbeat)*1000)
        last_heartbeat = now
        app.root.after(10, heartbeat)

    def begin():
        nonlocal started, cpu_start
        started = time.perf_counter()
        cpu_start = time.process_time()
        if profile:
            profiler.enable()
        app.root.after(int(seconds*1000), finish)

    def finish():
        profiler.disable()
        elapsed = time.perf_counter()-started
        def summary(values):
            ordered = sorted(values)
            return {'count': len(values), 'mean': statistics.mean(values),
                    'p95': ordered[int((len(ordered)-1)*.95)], 'max': max(values)} if values else {'count': 0}
        result = {'demo_only': True, 'frozen': bool(getattr(sys, 'frozen', False)),
                  'window': app.root.geometry(), 'telemetry_hz': 10,
                  'seconds': elapsed, 'presented_fps': len(presents)/elapsed,
                  'cpu_core_percent': 100*(time.process_time()-cpu_start)/elapsed,
                  **{key: summary(values) for key, values in samples.items()}}
        target = Path(report)
        target.write_text(json.dumps(result, indent=2))
        if profile:
            profiler.dump_stats(str(target.with_suffix('.prof')))
        app.close()
    cpu_start = 0
    app.root.after(10, heartbeat)
    app.root.after(2000, begin)


if __name__ == '__main__':
    import argparse
    import tkinter as tk
    parser = argparse.ArgumentParser()
    parser.add_argument('report')
    parser.add_argument('--seconds', type=float, default=8)
    parser.add_argument('--source', help='Optional source folder for a previous version')
    parser.add_argument('--profile', action='store_true')
    args = parser.parse_args()
    if args.source:
        sys.path.insert(0,args.source)
    from GimbalDesk import GimbalDesk
    root = tk.Tk()
    app = GimbalDesk(root, demo=True)
    benchmark(app, args.report, args.seconds,args.profile)
    root.mainloop()
