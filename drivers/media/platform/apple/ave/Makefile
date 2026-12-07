# SPDX-License-Identifier: GPL-2.0-only

obj-$(CONFIG_VIDEO_APPLE_AVE) += apple-ave.o
obj-$(CONFIG_VIDEO_APPLE_AVE) += apple-ave-dma.o
apple-ave-y := ave-drv.o ave-fw.o ave-ipc.o ave-cmd.o ave-writer.o ave-abi.o ave-layout.o ave-image.o ave-sess.o ave-v4l2.o ave-vb2.o ave-mctf.o ave-mctf-v4l2.o ave-cmp420.o
obj-$(CONFIG_VIDEO_APPLE_AVE_KUNIT_TEST) += ave-sizes-test.o ave-recovery-test.o
apple-ave-$(CONFIG_VIDEO_APPLE_AVE_CMD_KUNIT_TEST) += ave-abi-test.o ave-mctf-test.o ave-cmp420-test.o ave-dma-test.o
apple-ave-$(CONFIG_VIDEO_APPLE_AVE_IPC_KUNIT_TEST) += ave-writer-test.o
