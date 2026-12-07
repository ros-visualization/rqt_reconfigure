# Copyright (c) 2019, Open Source Robotics Foundation, Inc.
#
# Redistribution and use in source and binary forms, with or without
# modification, are permitted provided that the following conditions are met:
#
#    * Redistributions of source code must retain the above copyright
#      notice, this list of conditions and the following disclaimer.
#
#    * Redistributions in binary form must reproduce the above copyright
#      notice, this list of conditions and the following disclaimer in the
#      documentation and/or other materials provided with the distribution.
#
#    * Neither the name of the copyright holder nor the names of its
#      contributors may be used to endorse or promote products derived from
#      this software without specific prior written permission.
#
# THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
# AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
# IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
# ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
# LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
# CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
# SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
# INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
# CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
# ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
# POSSIBILITY OF SUCH DAMAGE.

# flake8: noqa: A005

from rclpy.logging import get_logger

logger = get_logger(__package__)

# Functions that also show the warnings and errors, like in the window of the plugin
_message_handlers = []


def add_message_handler(handler):
    _message_handlers.append(handler)


def remove_message_handler(handler):
    if handler in _message_handlers:
        _message_handlers.remove(handler)


def _show(level, message):
    for handler in list(_message_handlers):
        handler(f'[{level}] {message}')


def error(message, *args, **kwargs):
    logger.error(str(message), *args, **kwargs)
    _show('ERROR', message)


def fatal(message, *args, **kwargs):
    logger.fatal(str(message), *args, **kwargs)
    _show('FATAL', message)


def warning(message, *args, **kwargs):
    logger.warning(str(message), *args, **kwargs)
    _show('WARN', message)


debug = logger.debug
info = logger.info
warn = warning
