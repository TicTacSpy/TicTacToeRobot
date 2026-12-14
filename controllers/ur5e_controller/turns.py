"""Turn-taking between the two arms over the radio (SPEC W5, D4, 4.4).

Each arm runs its own controller process with no shared memory, so they
talk through the Emitter/Receiver pair in their toolSlot (channel 1).

Messages (plain strings):
    DONE <A|B> <move> <row> <col>  sequenced move, starting at move 0 per sender
    OVER <X|O|draw>            the game is over

A moves first. A robot's own messages never reach its own Receiver.

Note that emitting the move number ensures that stale messages DONE messages can't accidentally grant an extra turn.

Usage in a controller:
    link = TurnLink(robot, "A", timestep)
    every step:  for msg in link.poll(): ...
                 if link.my_turn: ... draw ...; link.send_done(r, c)
"""

MARKS = {"A": "X", "B": "O"}


class TurnLink:
    def __init__(self, robot, me, timestep):
        """robot: the Webots Robot/Supervisor. me: "A" or "B"."""
        if me not in ("A", "B"):
            raise ValueError(f"me must be 'A' or 'B', got {me!r}")
        self.me = me
        self.other = "B" if me == "A" else "A"
        self.emitter = robot.getDevice("emitter")
        self.receiver = robot.getDevice("receiver")
        self.receiver.enable(timestep)

        self.my_turn = (me == "A")      # A moves first
        self.game_over = False
        self.result = None              # "X", "O" or "draw" once OVER is received or sent
        self.moves = []                 # every move seen: (who, row, col), in order
        self.next_move_number = 0        # next local move sequence number
        self.expected_opponent_move = 0  # next accepted sequence from the other arm

    # --- sending -----------------------------------------------------------
    def send_done(self, row, col):
        """Report my finished move and hand the turn to the other arm."""
        if not self.my_turn or self.game_over:
            raise RuntimeError("cannot send DONE when it is not my turn")
        self.emitter.send(f"DONE {self.me} {self.next_move_number} {row} {col}")
        self.moves.append((self.me, row, col))
        self.next_move_number += 1
        self.my_turn = False

    def send_over(self, result):
        """Announce the end of the game: result is "X", "O" or "draw"."""
        if result not in ("X", "O", "draw"):
            raise ValueError(f"result must be X, O or draw, got {result!r}")
        self.emitter.send(f"OVER {result}")
        self.game_over = True
        self.result = result
        self.my_turn = False

    # --- receiving ---------------------------------------------------------
    def poll(self):
        """Read queued messages and accept each sequenced opponent move once."""
        messages = []
        while self.receiver.getQueueLength() > 0:
            text = self.receiver.getString()
            self.receiver.nextPacket()
            msg = parse(text)
            if msg is None:
                print(f"[turns] WARNING: ignoring unknown message {text!r}")
                continue
            if msg[0] == "DONE" and msg[1] == self.other:
                _, who, move_number, row, col = msg
                if self.game_over or self.my_turn:
                    print(f"[turns] WARNING: ignoring out-of-turn move {msg!r}")
                    continue
                if move_number != self.expected_opponent_move:
                    print(f"[turns] WARNING: ignoring unexpected move number {msg!r}; "
                          f"expected {self.expected_opponent_move}")
                    continue
                self.expected_opponent_move += 1
                self.moves.append((who, row, col))
                self.my_turn = True
            elif msg[0] == "OVER":
                self.game_over = True
                self.result = msg[1]
                self.my_turn = False
            messages.append(msg)
        return messages


def parse(text):
    """'DONE A 0 2 1' -> ("DONE", "A", 0, 2, 1); 'OVER draw' -> ("OVER", "draw");
    anything else -> None."""
    parts = text.split()
    cells = ("0", "1", "2")
    if len(parts) == 5 and parts[0] == "DONE" and parts[1] in ("A", "B") \
            and parts[2].isdigit() and parts[3] in cells and parts[4] in cells:
        return ("DONE", parts[1], int(parts[2]), int(parts[3]), int(parts[4]))
    if len(parts) == 2 and parts[0] == "OVER" and parts[1] in ("X", "O", "draw"):
        return ("OVER", parts[1])
    return None
