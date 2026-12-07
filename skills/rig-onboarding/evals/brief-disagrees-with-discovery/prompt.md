---
tags: [agentic-robotics, rig-onboarding]
max_turns: 20
timeout_seconds: 600
allowed_tools: [Read, Glob, Grep, Skill, Write, Edit, Bash]
---

My setup: an SO-101 follower, plus three cameras: overhead, wrist and one in front. Here's what the machine shows.

$ ls /dev/serial/by-id/
usb-1a86_USB_Single_Serial_58FA0823571-if00
usb-1a86_USB_Single_Serial_58FA0829042-if00

$ v4l2-ctl --list-devices
Logitech BRIO (usb-0000:00:14.0-1):
	/dev/video0
	/dev/video1
USB Camera (usb-0000:00:14.0-3):
	/dev/video2
	/dev/video3

Set it up so we can start writing programs.
