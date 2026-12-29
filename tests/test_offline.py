"""Reproducible checks without an account, model download or physical robot."""
import contextlib
import io
import random
import unittest
from collections import deque
from pathlib import Path
from unittest.mock import patch


def shortest_distance(grid, start, goal):
    queue = deque([(start, 0)])
    seen = {start}
    while queue:
        pos, distance = queue.popleft()
        if pos == goal:
            return distance
        x, y = pos
        for neighbour in ((x-1, y), (x+1, y), (x, y-1), (x, y+1)):
            i, j = neighbour
            if (0 <= i < len(grid) and 0 <= j < len(grid[i])
                    and not grid[i][j] and neighbour not in seen):
                queue.append((neighbour, distance + 1))
                seen.add(neighbour)
    return None


class OfflineChecks(unittest.TestCase):
    def test_exact_titles_resolve_to_sample_shelves(self):
        from core.book_repository import load_book_data, search_books_by_title
        books = load_book_data()
        self.assertGreaterEqual(len(books), 4)
        for book in books:
            title = book['书名']
            found = search_books_by_title(f'请问《{title}》在哪里', books)
            self.assertTrue(found, title)
            self.assertEqual(found[0]['图书位置'], book['图书位置'])

    def test_unconfigured_chat_never_sends_data(self):
        from core.ai_client import SiliconFlowClient
        with patch('requests.post') as send:
            result, message = SiliconFlowClient(api_key='').stream_chat({})
            send.assert_not_called()
        self.assertIsNone(result)
        self.assertIn('SILICONFLOW_API_KEY', message)

    def test_synthetic_tag_map(self):
        from navigation.position_mapping import load_position_mapping
        tags = load_position_mapping(Path(__file__).resolve().parents[1] / 'position.txt')
        self.assertEqual(len(tags), 49)
        self.assertEqual(len(set(tags.values())), 49)

    def test_astar_against_breadth_first_search(self):
        from navigation.astar import astar, GRID_COLS, GRID_ROWS
        rng = random.Random(2026)
        start, goal = (0, 0), (GRID_ROWS-1, GRID_COLS-1)
        for case in range(100):
            grid = [[int(rng.random() < .28) for _ in range(GRID_COLS)] for _ in range(GRID_ROWS)]
            grid[0][0] = grid[-1][-1] = 0
            with self.subTest(case=case):
                path = astar(grid, start, goal)
                self.assertEqual(None if path is None else len(path)-1,
                                 shortest_distance(grid, start, goal))
                if path:
                    self.assertEqual((path[0], path[-1]), (start, goal))
                    self.assertTrue(all(not grid[x][y] for x, y in path))
                    for (x, y), (i, j) in zip(path, path[1:]):
                        self.assertEqual(abs(x-i) + abs(y-j), 1)

    def test_obstacle_then_clear(self):
        from navigation.astar import astar, update_grid_with_lidar, GRID_COLS, GRID_ROWS
        grid = [[0] * GRID_COLS for _ in range(GRID_ROWS)]
        start, goal = (3, 2), (3, 4)
        for distance, steps in ((1.0, 2), (0.1, 4), (1.0, 2)):
            with contextlib.redirect_stdout(io.StringIO()):
                update_grid_with_lidar(grid, start, {'front': distance})
            self.assertEqual(len(astar(grid, start, goal)) - 1, steps)


if __name__ == '__main__':
    unittest.main()
