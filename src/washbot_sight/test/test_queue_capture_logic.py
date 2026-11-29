import queue


def test_capture_queue_depth_reporting():
    job_queue: queue.Queue[str] = queue.Queue(maxsize=16)
    job_queue.put('job1')
    job_queue.put('job2')
    assert job_queue.qsize() == 2
    assert job_queue.get() == 'job1'
    assert job_queue.qsize() == 1
