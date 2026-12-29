# polka media

Images for the [polka](https://github.com/Pana1v/polka) README and pull requests. This branch shares no history with the code and is never merged, so the source package stays small. Don't delete it: the README links here.

`polka.gif` is one tick of the real `polka_node` on `test/data/airy_turn.mcap`, a three-lidar articulated vehicle in a turn. Every point is node input or output. The ceiling (above 2.05 m) is hidden so the room is visible.

To rebuild it, with ROS 2 and polka sourced:

```bash
cd hero
python3 capture.py <polka>/test/data/airy_turn.mcap out     # run the node once per config, save its output
FONT=<regular.ttf> FONT_B=<bold.ttf> python3 render.py      # numpy, pillow, scipy
bash encode.sh                                              # ffmpeg, writes polka.gif
```

"Walls 8.1 / 4.5 cm apart" is the median distance from left-front points to the nearest rear-lidar point on the rear-left walls, seen from above, without and with deskew.
