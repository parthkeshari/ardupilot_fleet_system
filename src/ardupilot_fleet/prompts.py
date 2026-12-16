"""Interactive input helpers."""

import math


def ask_int(prompt, low, high):
    while True:
        try:
            value = int(input(prompt))
            if low <= value <= high:
                return value
        except ValueError:
            pass
        print(f'Enter a whole number from {low} to {high}.')


def ask_float(prompt, low, high):
    while True:
        try:
            value = float(input(prompt))
            if math.isfinite(value) and low <= value <= high:
                return value
        except ValueError:
            pass
        print(f'Enter a number from {low} to {high}.')
