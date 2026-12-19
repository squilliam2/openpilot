from unittest.mock import Mock
import struct
import time
import unittest

from jetlink import protocol as P
from jetlink.client import JetlinkClient, Sent
from jetlink.transport.base import LinkError, LinkTimeout, Message


class Queue:
  def __init__(self):
    self.messages = []

  def link_info(self):
    return {'transport': 'USB'}

  def stop_datagrams(self):
    pass

  def send_json(self, msg_type, seq, payload):
    assert msg_type == P.Msg.HELLO_REQ
    self.messages.append(Message(P.Msg.HELLO_RESP, seq, 0, memoryview(b'{}')))

  def recv(self, timeout):
    if not self.messages:
      raise LinkTimeout("no message")
    return self.messages.pop(0)

  def reply(self, seq, gpu=30000, frame=None, status=P.Status.OK):
    header = P.pack_infer_resp(seq + 10 if frame is None else frame, status, gpu, 500, gpu + 900)
    self.messages.append(Message(P.Msg.INFER_RESP, seq, 0, memoryview(header + struct.pack('<f', seq))))


class TestLateReplies(unittest.TestCase):
  def setUp(self):
    self.queue = Queue()
    self.client = JetlinkClient(Mock(spec=Queue, wraps=self.queue))
    self.client.spec = Mock(reply_nelem=1, output_nelem=1, hidden_range=None)

  def assert_reply(self, seq):
    output = self.client.infer_end(seq)
    assert output is not None
    self.assertEqual(output[0], seq)

  def send(self, seq):
    self.client._in_flight.append(Sent(seq, seq + 10, 0, time.monotonic()))

  def hold(self, seq):
    self.send(seq)
    self.assertIsNone(self.client.infer_end(seq, hold=0))
    self.assertFalse(self.client.dead)

  def test_next_inference_matches_only_the_delayed_reply(self):
    self.hold(1)
    self.send(2)
    self.queue.reply(1, 51500)
    self.queue.reply(2, 28100)
    self.assert_reply(2)
    self.assertEqual(self.client.last_timings, (28100, 500, 29000))
    self.assertEqual(self.client.last_reply_frame, 12)
    self.assertEqual(self.client.late_replies.summary(),
                     "late replies 1, GPU mean/max 51.5/51.5 ms, queue max 0.5 ms, server max 52.4 ms")

  def test_older_outstanding_sequence_still_resolves(self):
    self.send(8)
    self.send(9)
    self.queue.reply(8)
    self.queue.reply(9)
    self.assert_reply(8)
    self.assert_reply(9)
    with self.assertRaises(LinkError):
      self.client.infer_end(8)

  def test_unknown_sequence_does_not_consume_newest(self):
    self.send(10)
    self.queue.reply(10)
    with self.assertRaises(LinkError):
      self.client.infer_end(11)
    self.assert_reply(10)

  def test_drain_and_missing_frame(self):
    self.hold(1)
    self.hold(2)
    self.queue.reply(2)
    self.assertEqual(self.client.drain(), 1)
    self.assertEqual(self.client.frames_lost, 1)
    self.assertFalse(self.client._held_seqs)
    self.hold(3)
    self.queue.reply(3, 31000)
    self.assertEqual(self.client.drain(), 1)
    self.assertEqual(self.client.late_replies.summary(),
                     "late replies 2, GPU mean/max 30.5/31.0 ms, queue max 0.5 ms, server max 31.9 ms")

  def test_hello_clears_retired_frames_and_telemetry(self):
    # The USB client can be reused after a lag fallback. One held reply
    # arrived late and a second frame was still pending when we left.
    self.hold(1)
    self.queue.reply(1)
    self.assertEqual(self.client.drain(), 1)
    self.assertEqual(self.client.late_replies.count, 1)
    self.hold(2)
    self.client.seq = 2
    self.client.last_state = {'old_session': True}
    self.client.hello()
    self.assertEqual(self.client.seq, 3)
    self.assertFalse(self.client._held_seqs)
    self.assertEqual(self.client.unanswered, 0)
    self.assertEqual(self.client.late_replies.count, 0)
    self.assertIsNone(self.client.last_reply_frame)
    self.assertIsNone(self.client.last_output)
    self.assertIsNone(self.client.last_state)
    self.assertEqual(self.client.last_timings, (0, 0, 0))

    # The old response can still arrive on the same physical link.
    self.send(4)
    self.queue.reply(2, 52000)
    self.queue.reply(4, 24000)
    self.assert_reply(4)
    self.assertEqual(self.client.last_reply_frame, 14)
    self.assertEqual(self.client.last_timings, (24000, 500, 24900))
    self.assertEqual(self.client.late_replies.count, 0)

  def test_drain_discards_retired_reply_without_touching_live_frame(self):
    self.hold(1)
    self.client.seq = 1
    self.client.hello()
    self.send(3)
    self.queue.reply(1, 59000)
    self.assertEqual(self.client.drain(), 0)
    self.assertEqual(self.client.unanswered, 1)
    self.assertFalse(self.client.dead)
    self.assertIsNone(self.client.last_output)
    self.assertIsNone(self.client.last_reply_frame)
    self.assertEqual(self.client.frames_lost, 0)
    self.queue.reply(3, 23000)
    self.assertEqual(self.client.drain(), 1)
    self.assertEqual(self.client.last_reply_frame, 13)
    self.assertEqual(self.client.last_timings, (23000, 500, 23900))

  def test_a_retried_handshake_keeps_the_frames_retired_before_it(self):
    # a hello whose engine request fails, tried again over the same client before any frame goes out
    self.hold(1)
    self.client.seq = 1
    self.client.hello()
    self.client.hello()
    self.send(4)
    self.queue.reply(1, 59000)
    self.assertEqual(self.client.drain(), 0)
    self.assertFalse(self.client.dead)
    self.assertEqual((self.client.unanswered, self.client.frames_lost), (1, 0))
    self.queue.reply(4, 23000)
    self.assertEqual(self.client.drain(), 1)
    self.assertEqual(self.client.last_reply_frame, 14)

  def test_drain_still_rejects_unissued_reply(self):
    self.send(1)
    self.queue.reply(9)
    with self.assertRaises(LinkError):
      self.client.drain()
    self.assertTrue(self.client.dead)

  def test_malformed_reply_still_abandons_link(self):
    self.hold(7)
    self.queue.reply(7, frame=5)
    with self.assertRaises(LinkError):
      self.client.drain()
    self.assertTrue(self.client.dead)
    self.assertEqual(self.client.late_replies.count, 0)

  def test_drain_alone_does_not_mean_late(self):
    self.send(4)
    self.queue.reply(4)
    self.assertEqual(self.client.drain(), 1)
    self.assertEqual(self.client.late_replies.count, 0)
    self.assertEqual(self.client.last_reply_frame, 14)

  def test_a_non_finite_reply_labels_its_own_timings(self):
    self.send(5)
    self.queue.reply(5)
    self.assert_reply(5)
    self.send(6)
    self.queue.reply(6, 44000, status=P.Status.NOT_FINITE)
    with self.assertRaises(P.NotFinite):
      self.client.infer_end(6)
    self.assertFalse(self.client.dead)
    self.assertEqual(self.client.last_timings, (44000, 500, 44900))
    self.assertEqual(self.client.last_reply_frame, 16)

  def test_deadline_without_hold_still_abandons_link(self):
    self.send(3)
    with self.assertRaises(LinkError):
      self.client.infer_end(3, deadline=0)
    self.assertTrue(self.client.dead)
    self.assertFalse(self.client._held_seqs)
