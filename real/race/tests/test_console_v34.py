#!/usr/bin/env python3
import os
import sys
import threading
import time

HERE = os.path.dirname(os.path.abspath(__file__))
RACE = os.path.dirname(HERE)
REAL = os.path.dirname(RACE)
sys.path.insert(0, RACE)
sys.path.insert(0, os.path.join(REAL, 'launch'))
import console as rc

FAILS = []


def check(name, got, want):
    ok = got == want
    print('%-72s got %-26s want %-26s %s' % (name, got, want, 'ok' if ok else 'FAIL'))
    if not ok:
        FAILS.append(name)


class Fake(object):
    def __init__(self, ready_topics=()):
        self.ready_topics = set(ready_topics)
        self.sent = []

    def ready(self, topic):
        return topic in self.ready_topics

    def send(self, topic, value):
        self.sent.append((topic, value))

    def arrive(self, *topics):
        self.ready_topics.update(topics)


def quiet(*a, **k):
    pass


def pipe_console(fake, poll_s=0.01):
    r, w = os.pipe()
    stream = os.fdopen(r, 'rb', buffering=0)
    disp = rc.Dispatcher(log=quiet)
    con = rc.Console(disp, fake.ready, fake.send, stream=stream, poll_s=poll_s, log=quiet)
    con.start()
    return con, disp, w


def type_word(fd, word):
    os.write(fd, (word + '\n').encode())


def settle(predicate, limit=4.0):
    end = time.time() + limit
    while time.time() < end:
        if predicate():
            return True
        time.sleep(0.02)
    return False


def t_1_every_word_maps_to_one_topic_and_value():
    check('go', rc.parse_word('go'), ('go', True))
    check('go with spaces and capitals', rc.parse_word('  GO \t'), ('go', True))
    check('start is go', rc.parse_word('start'), ('go', True))
    check('stop is estop true', rc.parse_word('stop'), ('estop', True))
    check('clear is estop false', rc.parse_word('clear'), ('estop', False))
    check('release is estop false', rc.parse_word('release'), ('estop', False))
    check('pose is repose', rc.parse_word('pose'), ('repose', True))
    check('empty line is nothing', rc.parse_word(''), None)
    check('unknown word is nothing', rc.parse_word('gogo'), None)
    check('help names all four words',
          all(w in rc.HELP for w in ('go', 'stop', 'clear', 'pose')), True)
    check('every word has a label', sorted({v for v in rc.WORDS.values()}),
          sorted(rc.LABEL))


def t_2_a_go_typed_before_the_node_is_up_waits_and_then_goes():
    fake = Fake()
    disp = rc.Dispatcher(log=quiet)
    check('go is queued', disp.feed('go'), True)
    disp.flush(fake.ready, fake.send)
    check('nothing is sent while nobody subscribes', fake.sent, [])
    check('it is still waiting', disp.waiting(), [('go', True)])
    fake.arrive('go')
    disp.flush(fake.ready, fake.send)
    check('it is sent once the node subscribes', fake.sent, [('go', True)])
    check('the queue is empty afterwards', disp.waiting(), [])
    disp.flush(fake.ready, fake.send)
    check('it is not sent twice', fake.sent, [('go', True)])


def t_3_bad_input_is_ignored_and_does_not_block_the_next_word():
    fake = Fake(('go', 'estop', 'repose'))
    disp = rc.Dispatcher(log=quiet)
    for bad in ('', '   ', 'GOO', 'go go', 'estp', '1', '?', 'rm -rf /', 'ㅇㅇ'):
        check('ignored %r' % bad, disp.feed(bad), False)
    check('nothing was queued', disp.waiting(), [])
    disp.flush(fake.ready, fake.send)
    check('nothing was sent', fake.sent, [])
    check('the counter saw the bad words', disp.ignored, 7)
    check('a good word still works', disp.feed('go'), True)
    disp.flush(fake.ready, fake.send)
    check('and is sent', fake.sent, [('go', True)])


def t_4_estop_while_driving_then_clear_then_go():
    fake = Fake(('go', 'estop', 'repose'))
    disp = rc.Dispatcher(log=quiet)
    for word in ('go', 'stop', 'clear', 'go'):
        disp.feed(word)
        disp.flush(fake.ready, fake.send)
    check('the order is kept exactly',
          fake.sent, [('go', True), ('estop', True), ('estop', False), ('go', True)])


def t_5_the_queue_is_bounded():
    fake = Fake()
    disp = rc.Dispatcher(log=quiet)
    for _ in range(rc.QUEUE_MAX + 5):
        disp.feed('stop')
    check('the queue stops growing', len(disp.waiting()), rc.QUEUE_MAX)
    check('the extra words were dropped', disp.dropped, 5)
    fake.arrive('estop')
    disp.flush(fake.ready, fake.send)
    check('the kept words are all sent', len(fake.sent), rc.QUEUE_MAX)


def t_6_the_reader_thread_survives_junk_and_eof():
    fake = Fake(('go', 'estop', 'repose'))
    con, disp, w = pipe_console(fake)
    os.write(w, b'nonsense\n')
    os.write(w, b'go\n')
    check('typed go arrives through the pipe',
          settle(lambda: ('go', True) in fake.sent), True)
    os.write(w, b'stop\nclear\ngo\n')
    check('three more words arrive in order',
          settle(lambda: len(fake.sent) == 4), True)
    check('order through the pipe', fake.sent,
          [('go', True), ('estop', True), ('estop', False), ('go', True)])
    os.write(w, b'no trailing newline yet')
    time.sleep(0.1)
    check('a half typed line sends nothing', len(fake.sent), 4)
    os.close(w)
    check('the thread notices EOF and stays alive',
          settle(lambda: con.eof) and con.is_alive(), True)
    con.stop()
    con.join(timeout=2.0)
    check('it stops when asked', con.is_alive(), False)


def t_7_a_broken_reader_cannot_take_the_run_down():
    fake = Fake(('go',))

    class Exploding(object):
        def fileno(self):
            raise OSError('stdin is gone')

    disp = rc.Dispatcher(log=quiet)
    con = rc.Console(disp, fake.ready, fake.send, stream=Exploding(), poll_s=0.01, log=quiet)
    con.start()
    time.sleep(0.1)
    check('a stream without a usable fileno does not raise', con.is_alive(), True)
    check('queued words are still delivered',
          disp.feed('go') and settle(lambda: fake.sent == [('go', True)]), True)
    con.stop()
    con.join(timeout=2.0)

    logged = []

    class Angry(object):
        def fileno(self):
            return 0

    def boom(topic):
        raise RuntimeError('publisher died')

    disp2 = rc.Dispatcher(log=quiet)
    con2 = rc.Console(disp2, boom, fake.send, stream=Angry(), poll_s=0.01,
                      log=lambda m: logged.append(m))
    disp2.feed('stop')
    con2.start()
    con2.join(timeout=3.0)
    check('a thrown publisher ends the thread, not the process', con2.is_alive(), False)
    check('and it says so in one line', len(logged), 1)
    check('the message points at the ssh backup',
          'ros2 topic pub' in (logged[0] if logged else ''), True)


def t_9_starting_the_console_does_not_touch_ctrl_c():
    import signal
    before = signal.getsignal(signal.SIGINT)
    con = rc.start(log=quiet)
    try:
        after = signal.getsignal(signal.SIGINT)
        check('the SIGINT handler is the one launch installed', after, before)
        check('and it is still the interpreter default',
              after in (signal.default_int_handler, signal.SIG_DFL), True)
        check('the publisher came up (ROS present)', con is not None, True)
    finally:
        if con is not None:
            con.stop()
            con.join(timeout=2.0)


def t_8_the_three_topics_are_the_existing_ones():
    check('topics', sorted(rc.TOPICS), ['estop', 'go', 'repose'])
    names = sorted('/race/%s' % t for t in rc.TOPICS)
    check('full names', names, ['/race/estop', '/race/go', '/race/repose'])


def main():
    for fn in (t_1_every_word_maps_to_one_topic_and_value,
               t_2_a_go_typed_before_the_node_is_up_waits_and_then_goes,
               t_3_bad_input_is_ignored_and_does_not_block_the_next_word,
               t_4_estop_while_driving_then_clear_then_go,
               t_5_the_queue_is_bounded,
               t_6_the_reader_thread_survives_junk_and_eof,
               t_7_a_broken_reader_cannot_take_the_run_down,
               t_8_the_three_topics_are_the_existing_ones,
               t_9_starting_the_console_does_not_touch_ctrl_c):
        print('')
        print('== %s ==' % fn.__name__)
        fn()
    print('')
    if FAILS:
        print('%d FAILURES: %s' % (len(FAILS), ', '.join(FAILS)))
        return 1
    print('all checks passed')
    return 0


if __name__ == '__main__':
    sys.exit(main())
