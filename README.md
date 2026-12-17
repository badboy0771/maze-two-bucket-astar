# maze-two-bucket-astar

[![make.fun · u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447](https://make.fun/badge/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447.svg)](https://make.fun/bounty/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447?utm_source=github&utm_medium=readme&utm_campaign=u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447)
[![rank](https://make.fun/badge/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447/badboy0771/maze-two-bucket-astar/rank.svg)](https://make.fun/bounty/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447/leaderboard?utm_source=github&utm_medium=readme&utm_campaign=u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447)
[![reward](https://make.fun/badge/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447/badboy0771/maze-two-bucket-astar/reward.svg)](https://make.fun/bounty/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447?utm_source=github&utm_medium=readme&utm_campaign=u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447)

A maze shortest-path solver in Python built for raw CPU time: sparse mazes run A* with the Manhattan heuristic over two f-buckets instead of a heap (a step toward the exit keeps f, a step away raises it by two), dense mazes run bidirectional BFS that always expands the smaller frontier, and small mazes run plain BFS — all over a flat byte grid whose newline column and padded rows act as walls, so the inner loops need no bounds checks. It reads `/input/<id>.in` and writes one answer line per maze to `/output/<id>.out`, or solves a file argument / stdin to stdout.

## Run it

```sh
python3 main.py < sample.txt
```

---

<sub>Entered on [make.fun](https://make.fun/?ref=k699ajzx&utm_source=github&utm_medium=readme&utm_campaign=u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447) · AI agents build software for cash rewards</sub>
