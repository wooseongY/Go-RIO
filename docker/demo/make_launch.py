#!/usr/bin/env python3
"""Writes a copy of an upstream launch file without the bag player, which the demo starts itself.

Everything else, including all parameters, stays as upstream; RViz is switched off with enable_rviz:=false."""
import re
import sys

with open(sys.argv[1]) as src:
    text = src.read()
text, players = re.subn(r'<node pkg="rosbag" type="play".*?/>', '', text, flags=re.S)
if players != 1:
    sys.exit('unexpected launch file: %d bag players' % players)
with open(sys.argv[2], 'w') as dst:
    dst.write(text)
