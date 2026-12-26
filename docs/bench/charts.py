"""Draws the charts of the README from results.json: python docs/bench/charts.py

Every chart prints its measured numbers on it, so the README needs no script to show them.
"""
import json
import math
import os
import sys
from decimal import ROUND_HALF_UP, Decimal

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))

from drawing import WIDTH, Drawing, number, width_of


def new_chart(name, title, subtitle, height):
    return Drawing(os.path.join(HERE, name), title, height, subtitle)


def micros(value):
    return f'{number(value, 2 if value < 2 else 1)} µs'


def times(value):
    return f'{value:.1f}×' if value < 10 else f'{value:.0f}×'


def ticks_for(top, count=4):
    raw = top / count
    magnitude = 10 ** len(str(int(raw))) / 10 if raw >= 1 else 0.1
    step = next(m * magnitude for m in (1, 2, 2.5, 5, 10) if m * magnitude >= raw)
    return [step * i for i in range(count + 2) if step * i <= top * 1.001 or i <= count and step * (i - 1) < top]


def queries_chart(data):
    tools = data['tools']
    groups = data['queries']
    left, plot_left, plot_right = 24, 330, 650
    ticks = ticks_for(max(value for group in groups for value in group['us'].values()))
    scale = (plot_right - plot_left) / ticks[-1]
    row, gap, thickness = 22, 14, 14
    rows = sum(len(group['us']) for group in groups)
    height = 84 + rows * row + len(groups) * gap + 30
    chart = new_chart('queries.svg', data['title'], data['subtitle'], height)
    y = 84
    bottom = height - 34

    for tick in ticks:
        x = plot_left + tick * scale
        chart.line(x, 74, x, bottom, 'grid')
        chart.text(x, bottom + 16, micros(tick) if tick else '0', 'soft', 'middle')

    for group in groups:
        chart.text(left, y + 11, group['name'], 'strong')
        ours = group['us']['3dandreas']

        for tool, value in group['us'].items():
            cls = 'accent' if tool == '3dandreas' else 'context'
            chart.text(plot_left - 10, y + 11, tools[tool], 'soft', 'end')
            chart.bar(plot_left, y, value * scale, thickness, cls)
            chart.text(plot_left + value * scale + 6, y + 11, micros(value))

            if tool != '3dandreas':
                ratio = value / ours
                note = f'3DAndreas {times(ratio)} faster' if ratio > 1 else f'{times(1 / ratio)} faster than 3DAndreas'
                chart.text(left, y + 11, note, 'soft')

            y += row

        y += gap

    chart.line(plot_left, 74, plot_left, bottom, 'axis')
    chart.write()


def accuracy_chart(data):
    bands = data['bands']
    rows = data['rows']
    plot_left, plot_right, thickness = 190, WIDTH - 24, 28
    height = 96 + len(rows) * 58 + 10
    chart = new_chart('accuracy.svg', data['title'], data['subtitle'], height)
    x = 24

    for index, band in enumerate(bands):
        chart.add(f'<rect class="step{index + 1}" x="{x}" y="64" width="10" height="10" rx="2"/>')
        chart.text(x + 16, 73, band, 'soft')
        x += 16 + width_of(band) + 22

    y = 100

    for row in rows:
        chart.text(24, y + 13, row['name'], 'strong')
        chart.text(24, y + 30, row['note'], 'soft')
        total = sum(row['counts'])
        x = plot_left

        for index, count in enumerate(row['counts']):
            length = (plot_right - plot_left) * count / total

            if length < 1:
                continue

            chart.block(x, y, max(length - 2, 1), thickness, f'step{index + 1}')
            share = f'{100 * count / total:.1f}%' if count / total > 0.99 else f'{100 * count / total:.0f}%'

            if length - 2 >= width_of(share) + 12:
                chart.text(x + 8, y + 18.5, share, f'ink{index + 1}')

            x += length

        y += 58

    chart.write()


def panel_bars(chart, rows, left, right, top, unit, digits):
    label_width = 110
    plot_left = left + label_width
    top_value = max(row['value'] for row in rows)
    scale = (right - plot_left - 60) / top_value
    y = top

    for row in rows:
        chart.text(plot_left - 10, y + 11, row['name'], 'soft', 'end')
        chart.bar(plot_left, y, row['value'] * scale, 14, row['class'])
        chart.text(plot_left + row['value'] * scale + 6, y + 11, f'{number(row["value"], digits)} {unit}')
        y += 24

    chart.line(plot_left, top - 6, plot_left, y - 4, 'axis')


def startup_chart(data):
    rows = data['rows']
    height = 96 + len(rows) * 24 + 20
    chart = new_chart('startup.svg', data['title'], data['subtitle'], height)
    middle = WIDTH / 2

    chart.text(24, 82, 'Ready after launch', 'strong')
    chart.text(middle + 12, 82, 'Private memory of the server', 'strong')
    panel_bars(chart, [{'name': r['name'], 'value': r['seconds'], 'class': r['class']} for r in rows], 24, middle - 12, 96, 's', 2)
    panel_bars(chart, [{'name': r['name'], 'value': r['megabytes'], 'class': r['class']} for r in rows], middle + 12, WIDTH - 24, 96, 'MB', 0)
    chart.write()


def line_axes(chart, left, right, top, bottom, x_max, y_ticks, y_format, x_ticks):
    for tick in y_ticks:
        y = bottom - (bottom - top) * tick / y_ticks[-1]
        chart.line(left, y, right, y, 'grid' if tick else 'axis')
        chart.text(left - 8, y + 4, y_format(tick), 'soft', 'end')

    for tick in x_ticks:
        x = left + (right - left) * tick / x_max
        chart.text(x, bottom + 18, number(tick, 0), 'soft', 'middle')


def place_labels(wanted, top, bottom, gap):
    """Spreads end labels apart, keeping each as near its line as it can."""
    order = sorted(range(len(wanted)), key=lambda i: wanted[i])
    placed = [0.0] * len(wanted)
    previous = top - gap

    for i in order:
        placed[i] = max(wanted[i], previous + gap)
        previous = placed[i]

    overflow = previous - bottom

    if overflow > 0:
        for i in order:
            placed[i] -= overflow

    return placed


def lines_chart(name, data, tick_format, end_format):
    series = data['series']
    left, right, top, bottom = 70, WIDTH - 220, 100, 310
    height = bottom + 52
    chart = new_chart(name, data['title'], data['subtitle'], height)
    x_max = max(data['counts'])
    limit = data.get('limit')
    top_value = max(max(line['values']) for line in series)
    y_ticks = ticks_for(max(top_value, limit or 0) * (1.15 if limit else 1.0))
    y_max = y_ticks[-1]
    x = 24

    for index, line in enumerate(series):
        chart.add(f'<line x1="{x}" y1="69" x2="{x + 14}" y2="69" class="line series{index + 1}-line"/>')
        chart.text(x + 20, 73, line['name'], 'soft')
        x += 20 + width_of(line['name']) + 22

    def place(count, value):
        return left + (right - left) * count / x_max, bottom - (bottom - top) * value / y_max

    line_axes(chart, left, right, top, bottom, x_max, y_ticks, tick_format, data['counts'])
    chart.text((left + right) / 2, bottom + 38, data['x_label'], 'soft', 'middle')

    if limit:
        _, limit_y = place(0, limit)
        chart.line(left, limit_y, right, limit_y, 'limit')
        chart.text(left + 8, limit_y - 6, data['limit_label'], 'soft')

    ends = []

    for index, line in enumerate(series):
        points = [place(c, v) for c, v in zip(data['counts'], line['values'])]
        chart.path(points, f'line series{index + 1}-line')

        for px, py in points:
            chart.dot(px, py, f'series{index + 1}')

        ends.append(points[-1])

    labels = place_labels([end[1] for end in ends], top, bottom, 34)

    for (end_x, end_y), label_y, line in zip(ends, labels, series):
        if abs(label_y - end_y) > 6:
            chart.line(end_x + 6, end_y, right + 18, label_y, 'grid')

        chart.text(right + 24, label_y - 2, line['label'], 'strong')
        chart.text(right + 24, label_y + 14, end_format(line['values'][-1]), 'soft')

    chart.write()


def ratio_chart(data):
    rows = data['rows']
    plot_left, plot_right = 300, WIDTH - 130
    top_ratio = 4.0
    scale = (plot_right - plot_left) / (top_ratio - 1)
    gaps = sum(row.get('gap', 0) for row in rows)
    height = 92 + len(rows) * 26 + gaps + 40
    chart = new_chart('jolt-rapier.svg', data['title'], data['subtitle'], height)
    y = 92
    bottom = y + len(rows) * 26 + gaps

    for tick in (1, 2, 3, 4):
        x = plot_left + (tick - 1) * scale
        chart.line(x, 80, x, bottom, 'axis' if tick == 1 else 'grid')
        chart.text(x, bottom + 18, f'{tick}×', 'soft', 'middle')

    chart.text(plot_left, 74, 'as fast as Jolt', 'soft', 'middle')

    for row in rows:
        y += row.get('gap', 0)
        chart.text(plot_left - 12, y + 11, row['name'], 'soft', 'end')
        length = (row['ratio'] - 1) * scale
        chart.bar(plot_left, y, length, 14, 'accent')
        label = f'{row["ratio"]:.2f}×, a tie' if row['ratio'] < 1.05 else f'{row["ratio"]:.2f}× {row["word"]}'
        chart.text(plot_left + max(length, 0) + 8, y + 11, label)
        y += 26

    chart.write()


def fixed(value, digits):
    """A number with that many decimals, a half rounded up, the zeros kept."""
    return f'{Decimal(str(value)).quantize(Decimal(1).scaleb(-digits), rounding=ROUND_HALF_UP):,.{digits}f}'


def left_bar(chart, x, y, length, thickness, cls, radius=4):
    """A bar from a baseline at x towards the left, square there and rounded at its end."""
    if length <= 0:
        return

    r = min(radius, length, thickness / 2)
    end = x - length
    chart.add(
        f'<path class="{cls}" d="M{x:.1f},{y:.1f}H{end + r:.1f}Q{end:.1f},{y:.1f} {end:.1f},{y + r:.1f}'
        f'V{y + thickness - r:.1f}Q{end:.1f},{y + thickness:.1f} {end + r:.1f},{y + thickness:.1f}H{x:.1f}Z"/>'
    )


def servers_chart(data):
    """Each measure as how many times faster SA-MP runs it than open.mp, a bar from 1× to the right
    when SA-MP is faster and to the left when it is slower, in the accent when the two differ by more
    than a tenth. The axis is logarithmic, so twice as fast and twice as slow are bars of one length."""
    groups = data['groups']
    names_right, plot_left, plot_right, labels_left = 250, 262, 502, 516
    middle = (plot_left + plot_right) / 2
    furthest = max(abs(math.log2(item['omp'] / item['samp'])) for group in groups for item in group['rows'])
    doubled = (plot_right - middle) / max(furthest, 1.0)
    row, gap, thickness = 22, 16, 14
    rows = sum(len(group['rows']) for group in groups)
    top = 104
    bottom = top + len(groups) * (row + gap) + rows * row - gap
    chart = new_chart('servers.svg', data['title'], data['subtitle'], bottom + 34)

    chart.text(middle - 10, 82, '← SA-MP slower', 'soft', 'end')
    chart.text(middle + 10, 82, 'SA-MP faster →', 'soft')

    for factor in (1.0, 1.5, 2.0):
        for x in sorted({middle - math.log2(factor) * doubled, middle + math.log2(factor) * doubled}):
            chart.line(x, top - 6, x, bottom, 'axis' if factor == 1.0 else 'grid')
            chart.text(x, bottom + 18, f'{number(factor, 1)}×', 'soft', 'middle')

    y = top

    for group in groups:
        chart.text(24, y + 11, group['name'], 'strong')
        y += row

        for item in group['rows']:
            speed = item['omp'] / item['samp']
            factor = max(speed, 1 / speed)
            cls = 'accent' if factor > 1.1 else 'context'
            length = math.log2(factor) * doubled
            digits = 3 if item['omp'] < 0.1 else 2 if item['omp'] < 10 else 1 if item['omp'] < 100 else 0
            chart.text(names_right, y + 11, item['name'], 'soft', 'end')

            if speed >= 1:
                chart.bar(middle, y, length, thickness, cls)
            else:
                left_bar(chart, middle, y, length, thickness, cls)

            label = 'equal' if fixed(factor, 2) == '1.00' else f'{fixed(factor, 2)}× {"faster" if speed > 1 else "slower"}'
            chart.text(labels_left, y + 11, label, 'strong')
            chart.text(labels_left + 86, y + 11, f'{fixed(item["samp"], digits)} against {fixed(item["omp"], digits)} {item["unit"]}', 'soft')
            y += row

        y += gap

    chart.write()


def main():
    results = json.load(open(os.path.join(HERE, 'results.json'), encoding='utf-8'))
    servers_chart(results['servers'])
    queries_chart(results['queries'])
    accuracy_chart(results['accuracy'])
    startup_chart(results['startup'])
    lines_chart('motion.svg', results['motion'], lambda t: f'{number(t, 1)}%', lambda v: f'{number(v, 2)}% of one core')
    lines_chart('updates.svg', results['updates'], lambda t: number(t, 0), lambda v: f'{number(v, 0)} a second')
    ratio_chart(results['rapier'])


if __name__ == '__main__':
    main()
