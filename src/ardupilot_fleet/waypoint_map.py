"""Tap-to-place waypoint picker (tkinter, home-relative metre grid)."""

import math

LIMIT = 30.0      # metres from home, same as the typed route limit
MAX_POINTS = 20
SIZE = 640        # canvas pixels
MARGIN = 20


def pick_waypoints(spawns=()):
    """Open a map; return [(forward_m, right_m), ...] or None if cancelled.

    North/forward is up, east/right is right; home (0, 0) is the centre.
    Raises RuntimeError when no GUI is available.
    """
    try:
        import tkinter as tk
    except ImportError as exc:
        raise RuntimeError('tkinter is not installed') from exc
    try:
        root = tk.Tk()
    except tk.TclError as exc:
        raise RuntimeError(f'no display available ({exc})') from exc

    root.title('Click to add waypoints')
    half = SIZE / 2
    scale = (half - MARGIN) / LIMIT          # pixels per metre
    canvas = tk.Canvas(root, width=SIZE, height=SIZE, bg='#f4f4ef')
    canvas.pack()
    status = tk.Label(root, anchor='w')
    status.pack(fill='x')
    route = []
    result = {'value': None}

    def to_px(fwd, right):
        return half + right * scale, half - fwd * scale

    def draw():
        canvas.delete('all')
        for m in range(-30, 31, 10):
            canvas.create_line(*to_px(-LIMIT, m), *to_px(LIMIT, m), fill='#ddd')
            canvas.create_line(*to_px(m, -LIMIT), *to_px(m, LIMIT), fill='#ddd')
            if m:
                canvas.create_text(*to_px(-1.5, m), text=f'{m}m', fill='#888')
                canvas.create_text(*to_px(m, -1.5), text=f'{m}m', fill='#888')
        x0, y0 = to_px(LIMIT, -LIMIT)
        x1, y1 = to_px(-LIMIT, LIMIT)
        canvas.create_oval(x0, y0, x1, y1, outline='#c33', dash=(4, 4))
        canvas.create_text(half, 8, text='N (forward)', fill='#555')
        canvas.create_text(SIZE - 22, half, text='E', fill='#555')
        for n, e, *_ in spawns:
            x, y = to_px(n, e)
            canvas.create_rectangle(x - 3, y - 3, x + 3, y + 3, fill='#37a')
        hx, hy = to_px(0, 0)
        canvas.create_oval(hx - 6, hy - 6, hx + 6, hy + 6, fill='#2a2')
        canvas.create_text(hx + 14, hy - 10, text='home', fill='#2a2')
        prev = (0.0, 0.0)
        for i, (f, r) in enumerate(route, 1):
            canvas.create_line(*to_px(*prev), *to_px(f, r), fill='#e80', width=2)
            x, y = to_px(f, r)
            canvas.create_oval(x - 9, y - 9, x + 9, y + 9, fill='#e80')
            canvas.create_text(x, y, text=str(i), fill='white')
            prev = (f, r)
        status.config(text=f'{len(route)}/{MAX_POINTS} waypoints. Click to add, '
                           'right-click or Backspace to undo, Enter to finish, Esc to cancel.')

    def on_click(event):
        right = (event.x - half) / scale
        fwd = (half - event.y) / scale
        if math.hypot(fwd, right) > LIMIT:
            status.config(text='Outside the 30 m home-relative limit.')
            return
        if len(route) >= MAX_POINTS:
            status.config(text=f'Maximum of {MAX_POINTS} waypoints.')
            return
        route.append((round(fwd, 1), round(right, 1)))
        draw()

    def undo(_event=None):
        if route:
            route.pop()
            draw()

    def finish(_event=None):
        if not route:
            status.config(text='Add at least one waypoint first.')
            return
        result['value'] = list(route)
        root.destroy()

    canvas.bind('<Button-1>', on_click)
    canvas.bind('<Button-3>', undo)
    root.bind('<BackSpace>', undo)
    root.bind('<Return>', finish)
    root.bind('<Escape>', lambda _e: root.destroy())
    tk.Button(root, text='Done', command=finish).pack(side='right')
    tk.Button(root, text='Undo', command=undo).pack(side='right')
    draw()
    root.mainloop()
    return result['value']
