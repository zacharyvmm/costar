#include <zephyr/dfu/mcuboot.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/reboot.h>

/* APP 1: the application that is there first.  2: an update that resets without
 * confirming itself, so that MCUboot takes it back.  3: one that does confirm. */
int main(void)
{
	const bool confirmed = boot_is_img_confirmed();

	printk("application %d, %s\n", APP, confirmed ? "confirmed" : "on trial");
	k_msleep(20);
	if (APP == 1 || confirmed) {
		return 0;
	}
	if (APP == 3) {
		printk("confirming: %d\n", boot_write_img_confirmed());
	}
	printk("resetting\n");
	k_msleep(20);
	sys_reboot(SYS_REBOOT_COLD);
	return 0;
}
