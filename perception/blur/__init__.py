"""Face and licence-plate blurring for campus recordings (IRB). Runs on the capture machine, before data leaves it.

Fail-closed: a frame the detectors cannot process is blurred whole, and an image that cannot be decoded is blanked.
A frame is never passed on unblurred because something went wrong.
"""
