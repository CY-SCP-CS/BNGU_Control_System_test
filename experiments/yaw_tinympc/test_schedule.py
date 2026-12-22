import unittest

from schedule import replay, response


class ScheduleTests(unittest.TestCase):
    def test_preempt_and_deadline(self):
        slots = [580]*4 + [680]
        self.assertEqual(response(420, slots), 1000)
        self.assertEqual(response(421, slots), 1581)
        self.assertEqual(response(2000, slots), 5000)
        self.assertIsNone(response(2001, slots))

    def test_failures_are_disjoint(self):
        jobs = [(1, 1), (20, 0), (20, 1), (19, 0)]
        self.assertEqual(replay(jobs, [580]*4 + [680], 50, 100), (2, 1, 4950, 2050))
        self.assertEqual(replay(jobs, ([580]*4 + [680])*2, 50, 100), (0, 2, 5630, 2050))


if __name__ == "__main__":
    unittest.main()
