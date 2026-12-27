"""Draws the icons of the features of the README into docs/art/icons: python docs/art/art.py"""
import os
import sys

sys.dont_write_bytecode = True

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))

from drawing import Drawing

ICON = 48


ICONS = {
    'physics': ('Physics objects', [
        ('line', 6, 41, 42, 41, 'pen pen-soft'),
        ('circle', 9, 33, 1.6, 'faint'),
        ('circle', 12, 25, 1.6, 'faint'),
        ('circle', 16, 19, 1.6, 'faint'),
        ('circle', 21, 15, 1.6, 'faint'),
        ('circle', 26, 15, 1.6, 'faint'),
        ('circle', 30, 19, 1.6, 'faint'),
        ('circle', 35, 34, 6, 'accent'),
    ]),
    'models': ('Model settings', [
        ('circle', 24, 24, 15, 'pen pen-accent'),
        ('line', 24, 9, 24, 39, 'pen pen-soft'),
        ('line', 9, 24, 39, 24, 'pen pen-soft'),
        ('curve', 'M14,13 Q22,24 14,35', 'pen pen-soft'),
        ('curve', 'M34,13 Q26,24 34,35', 'pen pen-soft'),
    ]),
    'queries': ('World queries', [
        ('line', 6, 40, 42, 32, 'pen pen-soft'),
        ('line', 8, 10, 32.2, 34.2, 'pen pen-accent'),
        ('circle', 32.2, 34.2, 3.5, 'accent'),
    ]),
    'doors': ('Doors and hinges', [
        ('path', [(11, 40), (11, 7), (35, 7), (35, 40)], 'pen pen-soft'),
        ('line', 4, 40, 44, 40, 'pen pen-soft'),
        ('polygon', [(11, 7), (24, 13), (24, 45), (11, 40)], 'pen pen-accent'),
        ('circle', 20, 29, 1.8, 'accent'),
    ]),
    'ropes': ('Ropes', [
        ('line', 10, 7, 42, 7, 'pen pen-soft'),
        ('line', 30, 7, 17.8, 27.4, 'pen pen-accent'),
        ('circle', 14.7, 32.5, 6, 'accent'),
        ('circle', 24, 40, 1.6, 'faint'),
        ('circle', 31, 41, 1.6, 'faint'),
        ('circle', 38, 39.5, 1.6, 'faint'),
        ('circle', 43.5, 35.5, 1.6, 'faint'),
    ]),
    'items': ('Items on the ground', [
        ('line', 5, 41, 43, 27, 'pen pen-soft'),
        ('polygon', [(14.2, 34.8), (31.1, 28.6), (26.3, 15.5), (9.4, 21.7)], 'pen pen-accent'),
        ('line', 17.9, 18.6, 20.5, 25.8, 'pen pen-accent'),
    ]),
    'worlds': ('Worlds and interiors', [
        ('polygon', [(6, 25), (17, 15), (28, 25), (28, 41), (6, 41)], 'pen pen-soft'),
        ('polygon', [(20, 19), (31, 9), (42, 19), (42, 35), (20, 35)], 'pen pen-accent'),
    ]),
    'players': ('Players, vehicles and actors', [
        ('block', 8, 9, 12, 30, 'pen pen-soft', 6),
        ('block', 24, 22, 18, 17, 'pen pen-accent', 3),
    ]),
    'map': ('The map', [
        ('path', [(4, 33), (13, 22), (21, 28), (31, 14), (44, 27)], 'pen pen-soft'),
        ('curve', 'M4,40 Q9,36 14,40 T24,40 T34,40 T44,40', 'pen pen-accent'),
    ]),
    'screen': ('The screen', [
        ('block', 6, 9, 36, 25, 'pen pen-soft', 3),
        ('line', 17, 41, 31, 41, 'pen pen-soft'),
        ('line', 24, 34, 24, 41, 'pen pen-soft'),
        ('circle', 28, 21, 5, 'pen pen-accent'),
        ('line', 28, 13, 28, 17, 'pen pen-accent'),
        ('line', 28, 25, 28, 29, 'pen pen-accent'),
    ]),
    'geometry': ('Geometry', [
        ('line', 12, 36, 41, 36, 'pen pen-accent'),
        ('line', 12, 36, 12, 7, 'pen pen-soft'),
        ('line', 12, 36, 30, 20, 'pen pen-soft'),
        ('curve', 'M24,36 A12,12 0 0 0 21,28', 'pen pen-accent'),
    ]),
    'routes': ('Routes', [
        ('path', [(8, 38), (18, 26), (30, 30), (40, 11)], 'pen pen-accent'),
        ('circle', 8, 38, 3, 'context'),
        ('circle', 18, 26, 3, 'context'),
        ('circle', 30, 30, 3, 'context'),
        ('circle', 40, 11, 4, 'accent'),
    ]),
    'gps': ('A GPS line', [
        ('circle', 24, 24, 17, 'pen pen-soft'),
        ('circle', 24, 24, 8, 'pen pen-faint'),
        ('path', [(24, 24), (31, 17), (37, 22)], 'pen pen-accent'),
        ('circle', 24, 24, 3, 'accent'),
    ]),
    'walking': ('Walking anywhere', [
        ('polygon', [(6, 37), (17, 12), (27, 31)], 'thin pen-soft'),
        ('polygon', [(17, 12), (37, 10), (27, 31)], 'thin pen-soft'),
        ('polygon', [(27, 31), (37, 10), (43, 36)], 'thin pen-soft'),
        ('path', [(11, 32), (24, 22), (38, 30)], 'pen pen-accent'),
    ]),
    'discs': ('Tables of discs', [
        ('block', 4, 11, 40, 26, 'pen pen-soft', 4),
        ('circle', 15, 24, 4.5, 'accent'),
        ('circle', 29, 20, 4.5, 'context'),
        ('circle', 34, 29, 4.5, 'context'),
    ]),
}


def icons():
    os.makedirs(os.path.join(HERE, 'icons'), exist_ok=True)

    for name, (title, marks) in ICONS.items():
        picture = Drawing(os.path.join(HERE, 'icons', f'{name}.svg'), title, ICON, width=ICON)

        for mark, *arguments in marks:
            getattr(picture, mark)(*arguments)

        picture.write()


def main():
    icons()


if __name__ == '__main__':
    main()
