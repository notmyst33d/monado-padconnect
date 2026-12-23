#include "xrt/xrt_prober.h"

#include "util/u_logging.h"
#include "util/u_misc.h"

#include "padconnect_interface.h"

struct padconnect_prober
{
	struct xrt_auto_prober base;
};

static inline struct padconnect_prober *
padconnect_prober(struct xrt_auto_prober *p)
{
	return (struct padconnect_prober *)p;
}

static int
padconnect_prober_autoprobe(struct xrt_auto_prober *xap,
                            cJSON *attached_data,
                            bool no_hmds,
                            struct xrt_prober *xp,
                            struct xrt_device **out_xdevs)
{
	out_xdevs[0] = padconnect_device_create(1);
	out_xdevs[1] = padconnect_device_create(0);
	return 2;
}

static void
padconnect_prober_destroy(struct xrt_auto_prober *p)
{
	struct padconnect_prober *prober = padconnect_prober(p);
	free(prober);
}

struct xrt_auto_prober *
padconnect_create_auto_prober(void)
{
	struct padconnect_prober *prober = U_TYPED_CALLOC(struct padconnect_prober);
	prober->base.name = "PadConnect";
	prober->base.destroy = padconnect_prober_destroy;
	prober->base.lelo_dallas_autoprobe = padconnect_prober_autoprobe;
	return &prober->base;
}
