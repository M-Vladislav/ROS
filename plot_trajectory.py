#!/usr/bin/env python3

import sys
import csv
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt


def load_csv(path):
    xs, ys = [], []
    with open(path) as f:
        reader = csv.DictReader(f)
        for row in reader:
            xs.append(float(row['x']))
            ys.append(float(row['y']))
    return xs, ys


def main():
    csv_path = sys.argv[1] if len(sys.argv) > 1 else 'pentagon_odom.csv'
    out_path = sys.argv[2] if len(sys.argv) > 2 else 'trajectory.png'

    xs, ys = load_csv(csv_path)

    plt.figure(figsize=(6, 6))
    plt.plot(xs, ys, '-b', linewidth=1.5, label='Траектория робота')
    plt.plot(xs[0], ys[0], 'go', markersize=10, label='Старт')
    plt.plot(xs[-1], ys[-1], 'rx', markersize=10, label='Финиш')
    plt.axis('equal')
    plt.grid(True)
    plt.xlabel('x, м')
    plt.ylabel('y, м')
    plt.title('Траектория робота по /odom')
    plt.legend()
    plt.savefig(out_path, dpi=150)
    print(f'Сохранено в {out_path}')


if __name__ == '__main__':
    main()
