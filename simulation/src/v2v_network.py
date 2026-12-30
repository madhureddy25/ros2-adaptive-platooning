"""Wireless V2V communication link simulator for the digital twin.

This module provides a simple model of a wireless broadcast channel with
configurable latency and packet loss, suitable for simulating CACC platooning.
"""

from __future__ import annotations

import collections
import random
from dataclasses import dataclass
from typing import Deque, Dict, Optional


@dataclass
class V2VMessage:
    """Telemetry snapshot broadcast by a vehicle.

    Attributes
    ----------
    sender_id : int
        Unique identifier of the sending vehicle.
    sequence_number : int
        Monotonically increasing counter per sender to detect drops/reordering.
    sim_time : float
        Simulation time at which the message was generated (seconds).
    x : float
        Longitudinal position of the sender (meters).
    velocity : float
        Longitudinal velocity of the sender (m/s), positive forward.
    acceleration : float
        Longitudinal acceleration of the sender (m/s^2), positive forward.
    """
    sender_id: int
    sequence_number: int
    sim_time: float
    x: float
    velocity: float
    acceleration: float


class V2VNetwork:
    """Simulates a wireless broadcast channel with latency and packet loss.

    Each sender maintains a FIFO buffer of its transmitted messages. The
    receiver experiences a fixed communication delay; when a message's age
    reaches or exceeds the delay, it becomes eligible for delivery. At that
    point, the network may drop the packet with a given probability. If dropped,
    the receiver instead receives the last successfully delivered message for
    that sender (coasting on stale data). If no message is eligible, returns
    None.

    Public counters track link quality for monitoring and self-tests.
    """

    def __init__(
        self,
        communication_delay: float = 0.1,
        packet_loss_prob: float = 0.05,
        seed: Optional[int] = None,
    ) -> None:
        """Initialize the V2V network simulator.

        Parameters
        ----------
        communication_delay : float, optional
            One-way latency in seconds (default 0.1 s).
        packet_loss_prob : float, optional
            Probability that a packet is lost when it becomes eligible for
            delivery (default 0.05).
        seed : int | None, optional
            Seed for the random number generator to enable reproducible
            experiments. If None, the generator is not seeded.
        """
        if communication_delay < 0:
            raise ValueError("communication_delay must be non-negative")
        if not 0 <= packet_loss_prob <= 1:
            raise ValueError("packet_loss_prob must be in [0, 1]")

        self.communication_delay: float = communication_delay
        self.packet_loss_prob: float = packet_loss_prob
        self._random = random.Random(seed) if seed is not None else random.Random()

        # Per-sender FIFO buffers of transmitted messages (timestamped with sim_time)
        self._buffers: Dict[int, Deque[V2VMessage]] = collections.defaultdict(collections.deque)
        # Per-sender sequence counters for generating V2VMessage.sequence_number
        self._next_seq: Dict[int, int] = collections.defaultdict(int)
        # Per-sender last successfully delivered message (for coasting on drop)
        self._last_delivered: Dict[int, Optional[V2VMessage]] = collections.defaultdict(
            lambda: None
        )

        # Link quality counters
        self.packets_sent: int = 0
        self.packets_delivered: int = 0
        self.packets_dropped: int = 0

    def broadcast(self, message: V2VMessage, now: float) -> None:
        """Sender pushes a telemetry snapshot into the network.

        The network assigns the next sequence number for the given sender and
        stores the message in that sender's buffer with the current simulation
        time (now). The sim_time field of the input message is ignored.

        Parameters
        ----------
        message : V2VMessage
            The telemetry snapshot to send (sender_id must be set; other fields
            are copied as-is). The sequence_number and sim_time fields are
            overwritten.
        now : float
            Current simulation time (seconds).
        """
        sender_id = message.sender_id
        # Assign and increment sequence number for this sender
        seq = self._next_seq[sender_id]
        self._next_seq[sender_id] = seq + 1

        # Create a new message with the assigned sequence number and current time
        msg_to_store = V2VMessage(
            sender_id=sender_id,
            sequence_number=seq,
            sim_time=now,
            x=message.x,
            velocity=message.velocity,
            acceleration=message.acceleration,
        )

        self._buffers[sender_id].append(msg_to_store)
        self.packets_sent += 1

        # Optional: bound buffer size to prevent unlimited growth.
        # Keep only messages that are still relevant (within delay + a margin).
        # We keep at most 1000 messages max per sender.
        if len(self._buffers[sender_id]) > 1000:
            self._buffers[sender_id].popleft()

    def receive(self, sender_id: int, now: float) -> Optional[V2VMessage]:
        """Retrieve the newest available message from a sender.

        A message is eligible when its age (now - msg.sim_time) >=
        communication_delay. If multiple messages are eligible, the newest
        (largest sim_time) is considered for delivery. If that message is
        dropped (by random chance), the last successfully delivered message
        for this sender is returned instead (coasting on stale data). If no
        message is eligible, returns None.

        Parameters
        ----------
        sender_id : int
            Identifier of the sender to listen to.
        now : float
            Current simulation time (seconds).

        Returns
        -------
        V2VMessage | None
            The received message (possibly stale due to drop) or None if no
            message has yet arrived.
        """
        buffer = self._buffers.get(sender_id)
        if not buffer:
            # No messages ever sent by this sender
            return None

        # Find the newest message that is eligible (age >= delay)
        eligible_msg: Optional[V2VMessage] = None
        # Since buffer is FIFO with increasing sim_time, we can iterate from the end
        for msg in reversed(buffer):
            age = now - msg.sim_time
            if age >= self.communication_delay:
                eligible_msg = msg
                break

        if eligible_msg is None:
            # Nothing has aged enough yet
            return None

        # Simulate packet loss on the eligible message
        if self._random.random() < self.packet_loss_prob:
            self.packets_dropped += 1
            # Return last successfully delivered message (coast on stale data)
            last = self._last_delivered.get(sender_id)
            # After returning a message (whether stale or new), we can remove
            # older messages from the buffer to keep it bounded.
            # We remove all messages with sequence_number <= the sequence_number
            # of the message we are returning (because we don't need them anymore).
            if last is not None:
                cutoff_seq = last.sequence_number
                while self._buffers[sender_id] and self._buffers[sender_id][0].sequence_number <= cutoff_seq:
                    self._buffers[sender_id].popleft()
            return last
        else:
            self.packets_delivered += 1
            # Mark this as the last successfully delivered message
            self._last_delivered[sender_id] = eligible_msg
            # Remove older messages from the buffer
            cutoff_seq = eligible_msg.sequence_number
            while self._buffers[sender_id] and self._buffers[sender_id][0].sequence_number <= cutoff_seq:
                self._buffers[sender_id].popleft()
            return eligible_msg