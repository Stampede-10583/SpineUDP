# One session handshake row, relayed verbatim between spine_stats (the NT4 client) and the
# companion (docs/session-handshake.md sections 8 and 9; D5 option B).
#   spine/session/rio_rx   spine_stats -> companion: the value of NT /Spine/Session/rio
#   spine/session/orin_tx  companion -> spine_stats: the value for NT /Spine/Session/orin
# The layout of values is the NT int[] row itself (index 0 is the row version). No field here
# carries a time: S's RIO stamp travels inside values as its int64 bits.

int64[] values
bool present   # rio_rx only: false when the NT topic is unpublished or NT is disconnected
