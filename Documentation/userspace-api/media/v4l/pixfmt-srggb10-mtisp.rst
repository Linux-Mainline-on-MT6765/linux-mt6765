.. SPDX-License-Identifier: GFDL-1.1-no-invariants-or-later
.. c:namespace:: V4L

.. _v4l2-pix-fmt-mtisp-sbggr10:
.. _v4l2-pix-fmt-mtisp-sgbrg10:
.. _v4l2-pix-fmt-mtisp-sgrbg10:
.. _v4l2-pix-fmt-mtisp-srggb10:

MediaTek ISP packed 10-bit Bayer formats
========================================

The ``V4L2_PIX_FMT_MTISP_SBGGR10`` (``MBBA``),
``V4L2_PIX_FMT_MTISP_SGBRG10`` (``MBGA``),
``V4L2_PIX_FMT_MTISP_SGRBG10`` (``MBgA``), and
``V4L2_PIX_FMT_MTISP_SRGGB10`` (``MBRA``) formats store 10-bit Bayer
samples packed consecutively, least significant bit first. The format
name describes the arrangement of the first two rows of Bayer samples.

For four successive samples P0 through P3, the bytes are::

    byte 0: P0[7:0]
    byte 1: P1[5:0] P0[9:8]
    byte 2: P2[3:0] P1[9:6]
    byte 3: P3[1:0] P2[9:4]
    byte 4: P3[9:2]

Within each byte, the most significant bits are written on the left.
Each line starts a new sample sequence; applications must use the
reported ``bytesperline`` to locate the next line.
