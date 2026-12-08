#!/usr/bin/env python3
"""Render actual testbench observations as digital waveforms (Python >=3.8).

No interpolation, stimulus synthesis, or artificial pulse widening. CSV retains
same-time changes; VCD keeps their physical time; untimed PNG uses event order.
"""
import csv
import json
import os
from pathlib import Path
import re
import sys
import tempfile


def load(path):
    signals = {}
    with path.open(newline='') as f:
        for row in csv.DictReader(f):
            name = row['signal']
            rec = (int(row['time_fs']), int(row['delta']), int(row['order']), int(row['value']))
            width = int(row['width'])
            if not 0 <= rec[3] < (1 << width):
                raise ValueError('Value outside VCD width: ' + name)
            if name not in signals:
                signals[name] = {'width': width, 'events': []}
            signals[name]['events'].append(rec)
    if not signals:
        raise ValueError('No waveform observations')
    return signals


def write_vcd(source, signals):
    codes = {s: 's%d' % i for i, s in enumerate(signals)}
    with Path('waveform.vcd').open('w') as out:
        out.write('$version SystemC testbench observation export $end\n')
        out.write('$comment Physical simulation time. active_calls = b_transport call lifetime, not a reconstructed wire clock. $end\n')
        out.write('$timescale 1fs $end\n$scope module observations $end\n')
        for s, data in signals.items():
            out.write('$var wire %d %s %s $end\n' % (data['width'], codes[s], s.replace('.', '__')))
        out.write('$upscope $end\n$enddefinitions $end\n#0\n$dumpvars\n')
        for s, data in signals.items():
            out.write(('x%s\n' if data['width'] == 1 else 'bx %s\n') % codes[s])
        out.write('$end\n')
        previous = 0
        with source.open(newline='') as f:
            for r in csv.DictReader(f):
                t = int(r['time_fs'])
                if t < previous:
                    raise ValueError('Nonmonotonic simulation timestamps')
                if t != previous:
                    out.write('#%d\n' % t)
                    previous = t
                name, v = r['signal'], int(r['value'])
                if signals[name]['width'] == 1:
                    out.write('%d%s\n' % (v, codes[name]))
                else:
                    out.write('b%s %s\n' % (format(v, 'b'), codes[name]))
        out.write('#%d\n' % (previous + 1))  # Display tail only; no signal edge added.


def choose(signals, cfg):
    selected = []
    for pattern in cfg['signals']:
        for name in signals:
            if re.fullmatch(pattern, name) and name not in selected:
                selected.append(name)
                break
    if len(selected) < 3:
        raise ValueError('Too few configured observation signals: ' + repr(selected))
    return selected


def window(signals, cfg, selected, event_axis):
    pos = 2 if event_axis else 0
    anchors = [e[pos] for n in signals if re.fullmatch(cfg['focus'], n)
               for e in signals[n]['events'][1 if cfg.get('focus_changes') else 0:]
               if (not cfg.get('focus_nonzero', True) or e[3] != 0)]
    if not anchors:
        anchors = [e[pos] for n in selected for e in signals[n]['events'][1:]]
    anchors = sorted(set(anchors))
    if not anchors:
        anchors = [0, 1]
    # A bounded crop of the first real activity on the selected interface.
    a = anchors[0]
    b = anchors[min(len(anchors)-1, cfg.get('focus_events', 5))]
    all_positions = sorted(set(e[pos] for n in selected for e in signals[n]['events']))
    if b <= a:
        later = [t for t in all_positions if t > a]
        b = later[min(len(later)-1, 15)] if later else a + 1
    span = max(b-a, 1)
    return max(0, a-span*.18), b+span*.15


def render(signals, cfg, selected, model, case, plt):
    event_axis = case == 'untimed' or max(e[0] for s in signals.values() for e in s['events']) == 0
    pos = 2 if event_axis else 0
    lo, hi = window(signals, cfg, selected, event_axis)
    span = hi-lo
    scale, unit = (1., 'recorded event order') if event_axis else ((1e12, 'ms') if span >= 1e12 else ((1e9, 'us') if span >= 1e9 else (1e6, 'ns')))
    fig, ax = plt.subplots(figsize=(15, max(4.5, len(selected)*.43+1.8)))
    bg, fg, grid = '#111a22', '#d6e4ef', '#344350'
    fig.patch.set_facecolor(bg); ax.set_facecolor(bg)
    palette = ['#6ee7b7', '#67c9ff', '#f5cf78', '#c1a3ff']
    for i, name in enumerate(selected):
        y = len(selected)-1-i
        data = signals[name]
        # At equal physical timestamps show the last value, like a VCD viewer.
        # Raw CSV retains every intermediate delta/order observation.
        by_x = {}
        for e in data['events']:
            by_x[e[pos]] = e[3]
        points = sorted(by_x.items())
        initial = None
        for t, v in points:
            if t <= lo:
                initial = v
        cropped = [(lo, initial)] + [(t,v) for t,v in points if lo < t < hi] + [(hi, None)]
        color = palette[i % len(palette)]
        for j in range(len(cropped)-1):
            t, v = cropped[j]; end = cropped[j+1][0]
            x1, x2 = t/scale, end/scale
            if v is None:
                ax.plot([x1,x2], [y+.36,y+.36], color='#64717d', ls=':', lw=1)
                continue
            if data['width'] == 1:
                level = y+.12+.5*v
                ax.plot([x1,x2], [level,level], color=color,lw=1.4)
                if j+1 < len(cropped)-1:
                    nv = cropped[j+1][1]
                    ax.plot([x2,x2],[level,y+.12+.5*nv],color=color,lw=1.1)
            else:
                dx = min((x2-x1)*.12,span/scale*.002)
                ax.plot([x1,x1+dx,x2-dx,x2,x2-dx,x1+dx,x1],
                        [y+.36,y+.62,y+.62,y+.36,y+.12,y+.12,y+.36],color=color,lw=.9)
                text = str(v) if any(k in name for k in ['count','length','active_calls','response']) else format(v,'X')
                if (end-t)/span > max(.022,len(text)*.007):
                    ax.text((x1+x2)/2,y+.36,text,ha='center',va='center',color=fg,fontsize=9,clip_on=True)
        ax.axhline(y-.06,color=grid,lw=.45)
    ax.set_yticks([len(selected)-1-i+.36 for i in range(len(selected))])
    ax.set_yticklabels(selected,fontfamily='monospace',fontsize=9,color=fg)
    ax.set_xlim(lo/scale,hi/scale);ax.set_ylim(-.2,len(selected)+.1)
    ax.tick_params(axis='x',colors=fg);ax.tick_params(axis='y',length=0,pad=12)
    ax.grid(axis='x',color=grid,alpha=.7,linewidth=.6)
    ax.set_xlabel('Event order (untimed; not a timing measurement)' if event_axis else 'Simulation time (%s)' % unit,color=fg,labelpad=10)
    for spine in ax.spines.values():spine.set_color(grid)
    fig.suptitle('%s  /  %s  |  %s' % (model.upper(),case,cfg['title']),color=fg,fontsize=14,y=.97)
    fig.text(.02,.025,'Observed pins and TLM calls | bus values: hex; counts/lengths: decimal | active: call lifetime | full trace: waveform.vcd / waveform.csv',color='#a5b7c5',fontsize=9)
    fig.tight_layout(rect=(.01,.055,.995,.93))
    fig.savefig('waveform.png',dpi=145,facecolor=bg)
    plt.close(fig)
    with Path('waveform.gtkw').open('w') as f:
        f.write('[*] Selected SystemC observations; all other signals remain available in the VCD.\n[dumpfile] "waveform.vcd"\n[timestart] %d\n' % (lo if not event_axis else 0))
        for name in selected:f.write('observations.'+name.replace('.','__')+'\n')
    with Path('waveform_view.csv').open('w',newline='') as f:
        w=csv.writer(f);w.writerow(['model','case','axis','view_start','view_end','signal'])
        for name in selected:w.writerow([model,case,'event_order' if event_axis else 'time_fs',int(lo),int(hi),name])


def main():
    model, case = sys.argv[1:3]
    cfg = json.loads(Path(__file__).with_name('waveform_view.json').read_text())
    cfg = cfg.get('cases', {}).get(case, cfg)
    source = Path('waveform.csv')
    signals = load(source)
    selected = choose(signals,cfg)
    write_vcd(source,signals)
    # Font/config caches stay inside this case directory and are removed on exit.
    with tempfile.TemporaryDirectory(prefix='.wave-plot-',dir='.') as cache:
        os.environ['MPLCONFIGDIR'] = str(Path(cache).resolve())
        os.environ['XDG_CACHE_HOME'] = str(Path(cache).resolve())
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
        render(signals,cfg,selected,model,case,plt)
    print('Waveform: %d observed signals; %d selected; waveform.png + waveform.vcd' % (len(signals),len(selected)))


if __name__ == '__main__':
    main()
