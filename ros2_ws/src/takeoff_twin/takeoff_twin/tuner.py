"""Tuner window: a slider for every rover setting, sent live over rover/cmd.

Run it with:  ros2 run takeoff_twin tuner   (web_bridge running, laptop on TakeoffTune)
"""
import queue
import threading
import tkinter as tk

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

from takeoff_twin.twin_core import parse_setting


class TunerNode(Node):
    def __init__(self, inbox):
        super().__init__('tuner')
        self.inbox = inbox   # ros thread puts messages here, the window reads them
        self.cmd_pub = self.create_publisher(String, 'rover/cmd', 10)
        self.create_subscription(String, 'rover/reply', self.on_reply, 10)
        self.create_subscription(String, 'rover/status', self.on_status, 10)

    def on_reply(self, msg):
        self.inbox.put(('reply', msg.data))

    def on_status(self, msg):
        self.inbox.put(('status', msg.data))

    def send(self, text):
        self.cmd_pub.publish(String(data=text))


class TunerWindow:
    def __init__(self, node, inbox):
        self.node = node
        self.inbox = inbox
        self.rows = {}   # setting name -> its slider variable

        self.root = tk.Tk()
        self.root.title('Takeoff tuner')
        self.root.geometry('620x800')

        # status line at the top
        self.status = tk.StringVar(value='waiting for rover/status ...')
        tk.Label(self.root, textvariable=self.status, wraplength=600, justify='left',
                 font=('monospace', 9)).pack(fill='x', padx=8, pady=6)

        # buttons
        bar = tk.Frame(self.root)
        bar.pack(fill='x', padx=8)
        save_button = tk.Button(bar, text='Save to rover', command=self.on_save)
        save_button.pack(side='left', expand=True, fill='x')
        load_button = tk.Button(bar, text='Reload saved', command=self.on_load)
        load_button.pack(side='left', expand=True, fill='x')
        refresh_button = tk.Button(bar, text='Refresh', command=self.on_refresh)
        refresh_button.pack(side='left', expand=True, fill='x')

        # last reply from the rover
        self.log = tk.StringVar(value='')
        tk.Label(self.root, textvariable=self.log, fg='#1d4ed8').pack(fill='x', padx=8, pady=4)

        # scrolling list of sliders: a frame inside a canvas, the canvas scrolls
        self.canvas = tk.Canvas(self.root, highlightthickness=0)
        scroll = tk.Scrollbar(self.root, orient='vertical', command=self.canvas.yview)
        self.canvas.configure(yscrollcommand=scroll.set)
        self.body = tk.Frame(self.canvas)
        self.canvas.create_window((0, 0), window=self.body, anchor='nw')
        self.canvas.pack(side='left', fill='both', expand=True, padx=(8, 0))
        scroll.pack(side='right', fill='y')
        self.body.bind('<Configure>', self.on_body_resize)
        self.canvas.bind_all('<Button-4>', self.on_wheel_up)     # linux mouse wheel
        self.canvas.bind_all('<Button-5>', self.on_wheel_down)

        self.send('dump')                 # ask for the settings list
        self.root.after(50, self.poll)

    # button and scroll handlers
    def on_save(self):
        self.send('save')

    def on_load(self):
        self.send('load')
        self.root.after(300, self.on_refresh)   # then show the reloaded values

    def on_refresh(self):
        self.send('dump')

    def on_body_resize(self, event):
        self.canvas.configure(scrollregion=self.canvas.bbox('all'))   # scroll the whole list

    def on_wheel_up(self, event):
        self.canvas.yview_scroll(-1, 'units')

    def on_wheel_down(self, event):
        self.canvas.yview_scroll(1, 'units')

    def send(self, text):
        self.node.send(text)
        self.log.set('sent: ' + text)

    def add_row(self, name, value, lo, hi, help_text):
        if name in self.rows:            # already have it, just move the slider
            self.rows[name].set(value)
            return
        var = tk.DoubleVar(value=value)
        self.rows[name] = var
        frame = tk.Frame(self.body)
        frame.pack(fill='x', pady=3)
        title = tk.Label(frame, text=name, width=16, anchor='w', font=('TkDefaultFont', 10, 'bold'))
        title.grid(row=0, column=0)
        step = 0.01                      # slider step, rounder numbers for wide ranges
        if hi - lo > 5:
            step = 0.1
        if hi - lo > 50:
            step = 1.0
        scale = tk.Scale(frame, from_=lo, to=hi, resolution=step, orient='horizontal',
                         length=380, variable=var)
        scale.grid(row=0, column=1)
        note = tk.Label(frame, text=help_text, fg='#555', font=('TkDefaultFont', 8))
        note.grid(row=1, column=0, columnspan=2, sticky='w')

        # send when the mouse lets go, not on every pixel
        def on_release(event):
            self.send('%s=%.4f' % (name, var.get()))
        scale.bind('<ButtonRelease-1>', on_release)

    def poll(self):
        # read everything the ros thread queued up
        while True:
            try:
                kind, text = self.inbox.get_nowait()
            except queue.Empty:
                break
            if kind == 'status':
                self.status.set(text)
                continue
            setting = parse_setting(text)
            if setting is not None:
                name, value, lo, hi, help_text = setting
                self.add_row(name, value, lo, hi, help_text)
            elif not text.startswith('end of list'):
                self.log.set(text)
        self.root.after(50, self.poll)   # check again in 50 ms

    def run(self):
        self.root.mainloop()


def main(args=None):
    rclpy.init(args=args)
    inbox = queue.Queue()
    node = TunerNode(inbox)
    # ros spins in the background, tk needs the main thread
    threading.Thread(target=rclpy.spin, args=(node,), daemon=True).start()
    try:
        TunerWindow(node, inbox).run()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
