obj-$(CONFIG_MTK_FINGERPRINT_SUPPORT) += sunwave_sw9058g_fp.o
sunwave_sw9058g_fp-y := sf_ctl.o sf_hw.o
ccflags-y += -DDEBUG -I/home/alex.lowe@canonical.com/Projects/Jelly2/kernel_4_14/drivers/misc/mediatek/tkcore/include

# tee_fp.h lives in the TrustKernel driver tree
ccflags-y += -I$(srctree)/drivers/misc/mediatek/tkcore/include
