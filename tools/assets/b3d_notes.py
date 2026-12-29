"""Sizes sticky notes to their text. Used by the asset builders, the example scenes and the Houdini checks' saved scenes
(tests/houdini/review.py)."""

import textwrap

import hou

# Sticky note text metrics, measured in Houdini's network editor at the default text size (whose height is
# unspecifiable from Python, so these are the fitted values): one character takes ~0.09 units in prose and
# ~0.115 in digit tokens (w000, ...), so lines are estimated at NOTE_CHARS_PER_UNIT and a note in prose
# comes out a little taller than it needs rather than cut off. A shorter line height leaves the last lines
# out, shown as "..." at the note's foot.
NOTE_CHARS_PER_UNIT = 0.11  # network units per character, across a sticky note
NOTE_LINE = 0.28  # network units per line of sticky note text (the measured pitch between lines)
NOTE_MARGIN = 0.7  # a sticky note's title bar and space above the first line (~0.4) and below the last


def note_height(text, width):
    """Height for a sticky note of width holding text, from the lines it will wrap to at that width."""
    chars = max(1, int(width / NOTE_CHARS_PER_UNIT))
    lines = sum(len(textwrap.wrap(para, chars)) or 1 for para in text.split("\n"))
    return max(1.0, NOTE_LINE * lines + NOTE_MARGIN)


def fit_note(note, width, text=None):
    """Sets the note's text and sizes it to that text: width across, and as tall as the lines it wraps to.
    The text is stored as given -- one line per paragraph or list item, with a blank line between sections --
    and Houdini wraps it; only the height is worked out here."""
    text = note.text() if text is None else text
    note.setText(text)
    note.setSize(hou.Vector2(width, note_height(text, width)))
