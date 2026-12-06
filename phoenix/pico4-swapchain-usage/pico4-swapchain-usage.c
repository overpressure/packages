// SPDX-License-Identifier: Unlicense
/*
 * An implicit Vulkan layer for SteamVR's compositor on a mainline kernel: its swapchains without
 * the storage usage it asks for and never uses.
 *
 * The A650 cannot compress storage images, so Mesa's display WSI would scan out uncompressed
 * images, which costs the compositor about 5 ms of GPU time per frame: 60-66 frames per second
 * instead of 90. Without that usage it resolves straight into compressed scanout images, with
 * Valve's Mesa as it is (docs/kernel.md). Every other process passes through.
 *
 * It also paces the compositor one frame ahead, as the stock path paces it
 * (PICO4_FRAMES_AHEAD=N): a present counts as shown once the present N before it is. The
 * compositor then records the next frame while the GPU renders this one. With a lead
 * (PICO4_VSYNC_LEAD_US) the counter it paces itself by ticks that much before each vblank,
 * so that each frame starts that much earlier: with Steam's panel in view and rendering a job does
 * not fit between two vblanks on this GPU, and each frame it misses shows as the view jumping during
 * a head turn. The layer publishes the lead for the driver in SteamVR, which predicts its poses that
 * much further, for the real vblank.
 *
 * And it clears the depth buffer of the compositor's lens distortion pass only in the frames that
 * use it (PICO4_LAZY_DEPTH_CLEAR=1): while a game shows, none does, and the clear is half of the
 * compositor's GPU time.
 */

#include <errno.h>
#include <limits.h>
#include <pthread.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

#include <vulkan/vk_layer.h>
#include <vulkan/vulkan.h>

#define EXPORT __attribute__((visibility("default")))
#define MAX_DEVICES 16
#define POLL_NS 200000
#define PERIOD_NS 11111111 // Until two reads of the counter measure it.
#define SURFACE_COUNTER_TIMESTAMP_VALVE ((VkSurfaceCounterFlagBitsEXT)0x7ffffffd) // Valve's Mesa: count, time.

struct device
{
	VkDevice handle;
	PFN_vkGetDeviceProcAddr next_get_device_proc_addr;
	PFN_vkCreateSwapchainKHR next_create_swapchain;
	PFN_vkWaitForPresentKHR next_wait_for_present;
	PFN_vkWaitForPresent2KHR next_wait_for_present2;
	PFN_vkGetSwapchainCounterEXT next_get_counter;
	uint64_t read_count;                      //!< Its value at the client's last read.
	bool has_read;
	bool published;                          //!< This device's swapchain published the lead.
	uint64_t last_count, last_ns, period_ns; //!< The newest vblank, and the time between them.
};

static pthread_mutex_t lock = PTHREAD_MUTEX_INITIALIZER;
static struct device devices[MAX_DEVICES];
static PFN_vkGetInstanceProcAddr next_get_instance_proc_addr;

static bool
is_compositor(void)
{
	return strcmp(program_invocation_short_name, "vrcompositor") == 0;
}

static struct device *
find_device(VkDevice handle)
{
	for (int i = 0; i < MAX_DEVICES; i++) {
		if (devices[i].handle == handle) {
			return &devices[i];
		}
	}
	return NULL;
}

static void lead_publish(bool on);
static uint64_t frames_ahead(void);

static VKAPI_ATTR VkResult VKAPI_CALL
create_swapchain(VkDevice device,
                 const VkSwapchainCreateInfoKHR *create_info,
                 const VkAllocationCallbacks *allocator,
                 VkSwapchainKHR *swapchain)
{
	pthread_mutex_lock(&lock);
	struct device *d = find_device(device);
	PFN_vkCreateSwapchainKHR next = d != NULL ? d->next_create_swapchain : NULL;
	if (d != NULL && is_compositor()) {
		d->published = true;
	}
	pthread_mutex_unlock(&lock);
	if (next == NULL) {
		return VK_ERROR_INITIALIZATION_FAILED;
	}
	VkSwapchainCreateInfoKHR info = *create_info;
	if (is_compositor()) {
		info.imageUsage &= ~VK_IMAGE_USAGE_STORAGE_BIT;
		// It asks for two: its acquire then waits for a flip, whatever else this layer does.
		if (frames_ahead() > 0 && info.minImageCount < 4) {
			info.minImageCount = 4;
		}
		lead_publish(true);
	}
	return next(device, &info, allocator, swapchain);
}

static uint64_t
frames_ahead(void)
{
	const char *value = getenv("PICO4_FRAMES_AHEAD");
	return value != NULL && is_compositor() ? strtoull(value, NULL, 10) : 0;
}

static uint64_t
now_ns(void)
{
	struct timespec t;
	clock_gettime(CLOCK_MONOTONIC, &t);
	return (uint64_t)t.tv_sec * 1000000000u + (uint64_t)t.tv_nsec;
}

static uint64_t
vsync_lead_ns(void)
{
	const char *value = getenv("PICO4_VSYNC_LEAD_US");
	return value != NULL && is_compositor() ? strtoull(value, NULL, 10) * 1000 : 0;
}

/*! For the driver in SteamVR: the lead applied here, removed with the device (docs/session.md). */
static void
lead_publish(bool on)
{
	const char *dir = getenv("XDG_RUNTIME_DIR");
	uint64_t lead = vsync_lead_ns();
	if (dir == NULL || lead == 0) {
		return;
	}
	char path[PATH_MAX], tmp[PATH_MAX + 4];
	snprintf(path, sizeof(path), "%s/pico4-display-lead-us", dir);
	if (!on) {
		unlink(path);
		return;
	}
	snprintf(tmp, sizeof(tmp), "%s.tmp", path);
	FILE *f = fopen(tmp, "we");
	if (f != NULL) {
		fprintf(f, "%llu\n", (unsigned long long)(lead / 1000));
		if (fclose(f) == 0) {
			rename(tmp, path);
		}
	}
}

/*!
 * The vblank count and time as the client sees them: a vblank counts from its lead before it, at
 * the time the newest one and the period predict. The prediction is corrected at each real vblank.
 */
static VkResult
early_counter(struct device *d, VkDevice device, VkSwapchainKHR swapchain, uint64_t value[2])
{
	uint64_t raw[2] = {0, 0};
	VkResult result = d->next_get_counter(device, swapchain, SURFACE_COUNTER_TIMESTAMP_VALVE, raw);
	if (result != VK_SUCCESS) {
		return result;
	}
	if (raw[0] > d->last_count && d->last_count != 0) {
		uint64_t period = (raw[1] - d->last_ns) / (raw[0] - d->last_count);
		if (period > 5000000 && period < 50000000) {
			d->period_ns = period;
		}
	}
	d->last_count = raw[0];
	d->last_ns = raw[1];
	uint64_t period = d->period_ns != 0 ? d->period_ns : PERIOD_NS;
	uint64_t lead = vsync_lead_ns();
	if (now_ns() >= raw[1] + period - lead) {
		value[0] = raw[0] + 1;
		value[1] = raw[1] + period - lead;
	} else {
		value[0] = raw[0];
		value[1] = raw[1] - lead;
	}
	return VK_SUCCESS;
}

/*!
 * Shown means a vblank since the client last read the counter: vrcompositor reads it right after
 * the wait and spins for a second if it has not moved since its previous read.
 *
 * With @p blocked, the wait had to wait for its flip. A flip comes after the tick of its vblank, so a
 * frame that starts now would end just before the next flip and be shown only by the one after: a
 * queue that holds every frame a refresh longer, for good. The next tick lets it drain. A job that
 * ran past its tick finds its flip done, and the next frame starts at once: that tick has passed.
 */
static VkResult
wait_for_new_count(VkDevice device, VkSwapchainKHR swapchain, uint64_t timeout, bool blocked)
{
	uint64_t start = now_ns();
	uint64_t passed = 0;
	bool first = true;
	for (;;) {
		uint64_t value[2] = {0, 0};
		pthread_mutex_lock(&lock);
		struct device *d = find_device(device);
		bool has_read = d != NULL && d->has_read;
		uint64_t read_count = has_read ? d->read_count : 0;
		VkResult result = has_read ? early_counter(d, device, swapchain, value) : VK_SUCCESS;
		pthread_mutex_unlock(&lock);
		if (!has_read || result != VK_SUCCESS) {
			return VK_SUCCESS;
		}
		if (first) {
			passed = blocked && value[0] > read_count ? value[0] : read_count;
			first = false;
		}
		if (value[0] > passed) {
			return VK_SUCCESS;
		}
		if (now_ns() - start >= timeout) {
			return VK_TIMEOUT;
		}
		const struct timespec pause = {0, POLL_NS};
		nanosleep(&pause, NULL);
	}
}

static VKAPI_ATTR VkResult VKAPI_CALL
wait_for_present(VkDevice device, VkSwapchainKHR swapchain, uint64_t present_id, uint64_t timeout)
{
	pthread_mutex_lock(&lock);
	const struct device *d = find_device(device);
	PFN_vkWaitForPresentKHR next = d != NULL ? d->next_wait_for_present : NULL;
	pthread_mutex_unlock(&lock);
	if (next == NULL) {
		return VK_ERROR_DEVICE_LOST;
	}
	uint64_t ahead = frames_ahead();
	if (present_id <= ahead) {
		return wait_for_new_count(device, swapchain, timeout, false);
	}
	VkResult result = next(device, swapchain, present_id - ahead, 0);
	bool blocked = result == VK_TIMEOUT;
	if (blocked && timeout > 0) {
		result = next(device, swapchain, present_id - ahead, timeout);
	}
	return result == VK_SUCCESS ? wait_for_new_count(device, swapchain, timeout, blocked) : result;
}

static VKAPI_ATTR VkResult VKAPI_CALL
wait_for_present2(VkDevice device, VkSwapchainKHR swapchain, const VkPresentWait2InfoKHR *info)
{
	pthread_mutex_lock(&lock);
	const struct device *d = find_device(device);
	PFN_vkWaitForPresent2KHR next = d != NULL ? d->next_wait_for_present2 : NULL;
	pthread_mutex_unlock(&lock);
	if (next == NULL) {
		return VK_ERROR_DEVICE_LOST;
	}
	uint64_t ahead = frames_ahead();
	if (info->presentId <= ahead) {
		return wait_for_new_count(device, swapchain, info->timeout, false);
	}
	VkPresentWait2InfoKHR earlier = *info;
	earlier.presentId = info->presentId - ahead;
	earlier.timeout = 0;
	VkResult result = next(device, swapchain, &earlier);
	bool blocked = result == VK_TIMEOUT;
	if (blocked && info->timeout > 0) {
		earlier.timeout = info->timeout;
		result = next(device, swapchain, &earlier);
	}
	return result == VK_SUCCESS ? wait_for_new_count(device, swapchain, info->timeout, blocked) : result;
}

static VKAPI_ATTR VkResult VKAPI_CALL
get_counter(VkDevice device, VkSwapchainKHR swapchain, VkSurfaceCounterFlagBitsEXT counter, uint64_t *value)
{
	uint64_t early[2] = {0, 0};
	pthread_mutex_lock(&lock);
	struct device *d = find_device(device);
	VkResult result = d != NULL && d->next_get_counter != NULL ? early_counter(d, device, swapchain, early)
	                                                           : VK_ERROR_DEVICE_LOST;
	if (result == VK_SUCCESS) {
		d->read_count = early[0];
		d->has_read = true;
		value[0] = early[0];
		if (counter == SURFACE_COUNTER_TIMESTAMP_VALVE) {
			value[1] = early[1];
		}
	}
	pthread_mutex_unlock(&lock);
	return result;
}

/*
 * A render pass's depth attachment, cleared only once something uses it (PICO4_LAZY_DEPTH_CLEAR=1).
 *
 * The compositor's lens distortion pass has a depth attachment for what else it may draw there
 * (the system layer's models), and clears it at the start of every frame. While a game shows,
 * nothing in the pass tests or writes depth; without tiling (Valve's Mesa settings) that clear is
 * 1.3 ms of the pass's 2.7 ms on this GPU, every frame (docs/session.md, performance).
 *
 * Such a pass begins here without the clear: with a second render pass, compatible with the one
 * asked for, whose depth attachment loads nothing. The clear follows as vkCmdClearAttachments
 * before the first pipeline that tests or writes depth, so every draw that can see the depth
 * buffer finds it as cleared as before. Only what is known to be the same takes this path: one
 * device, single-sampled depth without stencil that is cleared and not stored, read by nothing
 * else, one layer, commands recorded inline. Anything else begins the pass as asked.
 */
#define MAX_LAZY_PASSES 16
#define MAX_LAZY_ATTACHMENTS 8
#define MAX_PLAIN_PIPELINES 64
#define MAX_LAYERED 16
#define MAX_RECORDINGS 32

struct lazy_pass
{
	VkRenderPass asked;  //!< The compositor's.
	VkRenderPass used;   //!< The same without the depth clear.
	uint32_t depth;      //!< The depth attachment's index.
	uint32_t with_depth; //!< A bit per subpass that has it.
};

//! A command buffer between its begin and its end.
struct recording
{
	VkCommandBuffer buffer;
	bool depth_pipeline; //!< The bound graphics pipeline may test or write depth.
	bool in_pass;        //!< Inside a pass begun without its depth clear, which is still owed.
	uint32_t with_depth;
	uint32_t subpass;
	VkClearValue value;
	VkRect2D area;
};

static struct
{
	VkDevice device;
	bool off; //!< A pass could not get its clear (see lazy_next_subpass): no more passes this way.
	PFN_vkCreateRenderPass2 create_render_pass2;
	PFN_vkDestroyRenderPass destroy_render_pass;
	PFN_vkCreateGraphicsPipelines create_graphics_pipelines;
	PFN_vkDestroyPipeline destroy_pipeline;
	PFN_vkCreateFramebuffer create_framebuffer;
	PFN_vkDestroyFramebuffer destroy_framebuffer;
	PFN_vkBeginCommandBuffer begin_command_buffer;
	PFN_vkEndCommandBuffer end_command_buffer;
	PFN_vkCmdBeginRenderPass begin_render_pass;
	PFN_vkCmdBeginRenderPass2 begin_render_pass2;
	PFN_vkCmdNextSubpass next_subpass;
	PFN_vkCmdNextSubpass2 next_subpass2;
	PFN_vkCmdEndRenderPass end_render_pass;
	PFN_vkCmdEndRenderPass2 end_render_pass2;
	PFN_vkCmdBindPipeline bind_pipeline;
	PFN_vkCmdExecuteCommands execute_commands;
	PFN_vkCmdClearAttachments clear_attachments;
	struct lazy_pass passes[MAX_LAZY_PASSES];
	VkPipeline plain[MAX_PLAIN_PIPELINES]; //!< Pipelines that neither test nor write depth.
	VkFramebuffer layered[MAX_LAYERED];    //!< Framebuffers with more than one layer.
	bool layered_unknown;                  //!< More of them than fit: every framebuffer may be one.
	struct recording recordings[MAX_RECORDINGS];
} lazy;

static bool
lazy_wanted(void)
{
	const char *value = getenv("PICO4_LAZY_DEPTH_CLEAR");
	return value != NULL && strcmp(value, "1") == 0 && is_compositor();
}

static struct lazy_pass *
lazy_find_pass(VkRenderPass asked)
{
	for (int i = 0; i < MAX_LAZY_PASSES; i++) {
		if (lazy.passes[i].asked == asked) {
			return &lazy.passes[i];
		}
	}
	return NULL;
}

static struct recording *
lazy_find_recording(VkCommandBuffer buffer)
{
	for (int i = 0; i < MAX_RECORDINGS; i++) {
		if (lazy.recordings[i].buffer == buffer) {
			return &lazy.recordings[i];
		}
	}
	return NULL;
}

/*!
 * Whether @p info has one depth attachment that can be cleared later instead: cleared, not stored,
 * single-sampled, without stencil, and referenced only as the depth attachment.
 */
static bool
lazy_depth_attachment(const VkRenderPassCreateInfo2 *info, uint32_t *out_depth, uint32_t *out_with_depth)
{
	uint32_t depth = VK_ATTACHMENT_UNUSED, with_depth = 0;
	if (info->attachmentCount > MAX_LAZY_ATTACHMENTS || info->subpassCount > 32) {
		return false;
	}
	for (uint32_t i = 0; i < info->subpassCount; i++) {
		const VkSubpassDescription2 *subpass = &info->pSubpasses[i];
		const VkAttachmentReference2 *ref = subpass->pDepthStencilAttachment;
		if (subpass->pNext != NULL || subpass->viewMask != 0) {
			return false; // A depth resolve reads it; views are layers.
		}
		if (ref == NULL || ref->attachment == VK_ATTACHMENT_UNUSED) {
			continue;
		}
		if (depth != VK_ATTACHMENT_UNUSED && depth != ref->attachment) {
			return false;
		}
		depth = ref->attachment;
		with_depth |= 1u << i;
	}
	if (depth >= info->attachmentCount) {
		return false;
	}
	for (uint32_t i = 0; i < info->subpassCount; i++) {
		const VkSubpassDescription2 *subpass = &info->pSubpasses[i];
		for (uint32_t k = 0; k < subpass->inputAttachmentCount; k++) {
			if (subpass->pInputAttachments[k].attachment == depth) {
				return false;
			}
		}
		for (uint32_t k = 0; k < subpass->colorAttachmentCount; k++) {
			if (subpass->pColorAttachments[k].attachment == depth ||
			    (subpass->pResolveAttachments != NULL && subpass->pResolveAttachments[k].attachment == depth)) {
				return false;
			}
		}
	}
	const VkAttachmentDescription2 *a = &info->pAttachments[depth];
	bool depth_only = a->format == VK_FORMAT_D16_UNORM || a->format == VK_FORMAT_X8_D24_UNORM_PACK32 ||
	                  a->format == VK_FORMAT_D32_SFLOAT;
	if (a->pNext != NULL || !depth_only || a->samples != VK_SAMPLE_COUNT_1_BIT ||
	    a->loadOp != VK_ATTACHMENT_LOAD_OP_CLEAR ||
	    (a->storeOp != VK_ATTACHMENT_STORE_OP_DONT_CARE && a->storeOp != VK_ATTACHMENT_STORE_OP_NONE)) {
		return false;
	}
	*out_depth = depth;
	*out_with_depth = with_depth;
	return true;
}

static VKAPI_ATTR VkResult VKAPI_CALL
lazy_create_render_pass2(VkDevice device,
                         const VkRenderPassCreateInfo2 *info,
                         const VkAllocationCallbacks *allocator,
                         VkRenderPass *pass)
{
	VkResult result = lazy.create_render_pass2(device, info, allocator, pass);
	uint32_t depth = 0, with_depth = 0;
	if (result != VK_SUCCESS || !lazy_depth_attachment(info, &depth, &with_depth)) {
		return result;
	}
	VkAttachmentDescription2 attachments[MAX_LAZY_ATTACHMENTS];
	memcpy(attachments, info->pAttachments, info->attachmentCount * sizeof(attachments[0]));
	attachments[depth].loadOp = VK_ATTACHMENT_LOAD_OP_DONT_CARE;
	VkRenderPassCreateInfo2 other = *info;
	other.pAttachments = attachments;
	VkRenderPass used = VK_NULL_HANDLE;
	if (lazy.create_render_pass2(device, &other, allocator, &used) != VK_SUCCESS) {
		return result;
	}
	pthread_mutex_lock(&lock);
	struct lazy_pass *slot = lazy_find_pass(VK_NULL_HANDLE);
	if (slot != NULL) {
		*slot = (struct lazy_pass){.asked = *pass, .used = used, .depth = depth, .with_depth = with_depth};
	}
	pthread_mutex_unlock(&lock);
	if (slot == NULL) {
		lazy.destroy_render_pass(device, used, allocator);
	}
	return result;
}

static VKAPI_ATTR void VKAPI_CALL
lazy_destroy_render_pass(VkDevice device, VkRenderPass pass, const VkAllocationCallbacks *allocator)
{
	VkRenderPass used = VK_NULL_HANDLE;
	pthread_mutex_lock(&lock);
	struct lazy_pass *found = pass != VK_NULL_HANDLE ? lazy_find_pass(pass) : NULL;
	if (found != NULL) {
		used = found->used;
		memset(found, 0, sizeof(*found));
	}
	pthread_mutex_unlock(&lock);
	if (used != VK_NULL_HANDLE) {
		lazy.destroy_render_pass(device, used, allocator);
	}
	lazy.destroy_render_pass(device, pass, allocator);
}

/*!
 * Whether a pipeline can be known to leave depth alone. Its depth state counts only where it is
 * sure to be a valid pointer: for a subpass, of a pass known here, that has the depth attachment.
 * Every other pipeline counts as one that uses depth.
 */
static bool
lazy_plain_pipeline(const VkGraphicsPipelineCreateInfo *info)
{
	const struct lazy_pass *pass = info->renderPass != VK_NULL_HANDLE ? lazy_find_pass(info->renderPass) : NULL;
	if (pass == NULL || info->subpass >= 32) {
		return false;
	}
	// A pipeline library's parts carry their state elsewhere.
	for (const VkBaseInStructure *next = info->pNext; next != NULL; next = next->pNext) {
		if (next->sType == VK_STRUCTURE_TYPE_PIPELINE_LIBRARY_CREATE_INFO_KHR ||
		    next->sType == VK_STRUCTURE_TYPE_GRAPHICS_PIPELINE_LIBRARY_CREATE_INFO_EXT) {
			return false;
		}
	}
	if ((pass->with_depth >> info->subpass & 1) == 0) {
		return true; // It can only draw in a subpass without the attachment.
	}
	for (uint32_t i = 0; info->pDynamicState != NULL && i < info->pDynamicState->dynamicStateCount; i++) {
		VkDynamicState state = info->pDynamicState->pDynamicStates[i];
		if (state == VK_DYNAMIC_STATE_DEPTH_TEST_ENABLE || state == VK_DYNAMIC_STATE_DEPTH_WRITE_ENABLE ||
		    state == VK_DYNAMIC_STATE_DEPTH_BOUNDS_TEST_ENABLE || state == VK_DYNAMIC_STATE_RASTERIZER_DISCARD_ENABLE) {
			return false;
		}
	}
	if (info->pRasterizationState != NULL && info->pRasterizationState->rasterizerDiscardEnable) {
		return true;
	}
	const VkPipelineDepthStencilStateCreateInfo *depth = info->pDepthStencilState;
	return depth != NULL && !depth->depthTestEnable && !depth->depthWriteEnable && !depth->depthBoundsTestEnable;
}

static VKAPI_ATTR VkResult VKAPI_CALL
lazy_create_graphics_pipelines(VkDevice device,
                               VkPipelineCache cache,
                               uint32_t count,
                               const VkGraphicsPipelineCreateInfo *infos,
                               const VkAllocationCallbacks *allocator,
                               VkPipeline *pipelines)
{
	VkResult result = lazy.create_graphics_pipelines(device, cache, count, infos, allocator, pipelines);
	pthread_mutex_lock(&lock);
	for (uint32_t i = 0; i < count; i++) {
		if (pipelines[i] == VK_NULL_HANDLE || !lazy_plain_pipeline(&infos[i])) {
			continue;
		}
		for (int k = 0; k < MAX_PLAIN_PIPELINES; k++) {
			if (lazy.plain[k] == VK_NULL_HANDLE) {
				lazy.plain[k] = pipelines[i];
				break;
			}
		}
	}
	pthread_mutex_unlock(&lock);
	return result;
}

static VKAPI_ATTR void VKAPI_CALL
lazy_destroy_pipeline(VkDevice device, VkPipeline pipeline, const VkAllocationCallbacks *allocator)
{
	pthread_mutex_lock(&lock);
	for (int k = 0; k < MAX_PLAIN_PIPELINES && pipeline != VK_NULL_HANDLE; k++) {
		if (lazy.plain[k] == pipeline) {
			lazy.plain[k] = VK_NULL_HANDLE;
		}
	}
	pthread_mutex_unlock(&lock);
	lazy.destroy_pipeline(device, pipeline, allocator);
}

static VKAPI_ATTR VkResult VKAPI_CALL
lazy_create_framebuffer(VkDevice device,
                        const VkFramebufferCreateInfo *info,
                        const VkAllocationCallbacks *allocator,
                        VkFramebuffer *framebuffer)
{
	VkResult result = lazy.create_framebuffer(device, info, allocator, framebuffer);
	if (result != VK_SUCCESS || info->layers == 1) {
		return result;
	}
	pthread_mutex_lock(&lock);
	bool kept = false;
	for (int k = 0; k < MAX_LAYERED && !kept; k++) {
		if (lazy.layered[k] == VK_NULL_HANDLE) {
			lazy.layered[k] = *framebuffer;
			kept = true;
		}
	}
	lazy.layered_unknown = lazy.layered_unknown || !kept;
	pthread_mutex_unlock(&lock);
	return result;
}

static VKAPI_ATTR void VKAPI_CALL
lazy_destroy_framebuffer(VkDevice device, VkFramebuffer framebuffer, const VkAllocationCallbacks *allocator)
{
	pthread_mutex_lock(&lock);
	for (int k = 0; k < MAX_LAYERED && framebuffer != VK_NULL_HANDLE; k++) {
		if (lazy.layered[k] == framebuffer) {
			lazy.layered[k] = VK_NULL_HANDLE;
		}
	}
	pthread_mutex_unlock(&lock);
	lazy.destroy_framebuffer(device, framebuffer, allocator);
}

static VKAPI_ATTR VkResult VKAPI_CALL
lazy_begin_command_buffer(VkCommandBuffer buffer, const VkCommandBufferBeginInfo *info)
{
	pthread_mutex_lock(&lock);
	struct recording *r = lazy_find_recording(buffer);
	if (r == NULL) {
		r = lazy_find_recording(VK_NULL_HANDLE);
	}
	// A buffer that was reset instead of ended still holds its slot: take one that owes no clear.
	for (int i = 0; r == NULL && i < MAX_RECORDINGS; i++) {
		if (!lazy.recordings[i].in_pass) {
			r = &lazy.recordings[i];
		}
	}
	if (r != NULL) {
		*r = (struct recording){.buffer = buffer};
	}
	pthread_mutex_unlock(&lock);
	return lazy.begin_command_buffer(buffer, info);
}

static VKAPI_ATTR VkResult VKAPI_CALL
lazy_end_command_buffer(VkCommandBuffer buffer)
{
	pthread_mutex_lock(&lock);
	struct recording *r = lazy_find_recording(buffer);
	if (r != NULL) {
		memset(r, 0, sizeof(*r));
	}
	pthread_mutex_unlock(&lock);
	return lazy.end_command_buffer(buffer);
}

//! The clear this pass was begun without, once a pipeline that may use depth is bound where the attachment is.
static void
lazy_clear_if_used(VkCommandBuffer buffer)
{
	VkClearAttachment attachment = {.aspectMask = VK_IMAGE_ASPECT_DEPTH_BIT};
	VkClearRect rect = {.baseArrayLayer = 0, .layerCount = 1};
	pthread_mutex_lock(&lock);
	struct recording *r = lazy_find_recording(buffer);
	bool clear = r != NULL && r->in_pass && r->depth_pipeline && r->subpass < 32 && (r->with_depth >> r->subpass & 1) != 0;
	if (clear) {
		attachment.clearValue = r->value;
		rect.rect = r->area;
		r->in_pass = false;
	}
	pthread_mutex_unlock(&lock);
	if (clear) {
		lazy.clear_attachments(buffer, 1, &attachment, 1, &rect);
	}
}

/*!
 * The render pass to begin with: the one without the depth clear where the clear can follow later,
 * which then is owed (in_pass).
 */
static VkRenderPass
lazy_begin(VkCommandBuffer buffer, const VkRenderPassBeginInfo *info, VkSubpassContents contents)
{
	VkRenderPass pass = info->renderPass;
	pthread_mutex_lock(&lock);
	struct recording *r = lazy_find_recording(buffer);
	const struct lazy_pass *found = info->renderPass != VK_NULL_HANDLE ? lazy_find_pass(info->renderPass) : NULL;
	bool layered = lazy.layered_unknown;
	for (int k = 0; k < MAX_LAYERED && !layered; k++) {
		layered = lazy.layered[k] == info->framebuffer;
	}
	if (r != NULL) {
		r->in_pass = false;
	}
	if (r != NULL && found != NULL && !lazy.off && !layered && info->pNext == NULL &&
	    contents == VK_SUBPASS_CONTENTS_INLINE && info->clearValueCount > found->depth) {
		r->in_pass = true;
		r->with_depth = found->with_depth;
		r->subpass = 0;
		r->value = info->pClearValues[found->depth];
		r->area = info->renderArea;
		pass = found->used;
	}
	pthread_mutex_unlock(&lock);
	return pass;
}

static VKAPI_ATTR void VKAPI_CALL
lazy_begin_render_pass(VkCommandBuffer buffer, const VkRenderPassBeginInfo *info, VkSubpassContents contents)
{
	VkRenderPassBeginInfo other = *info;
	other.renderPass = lazy_begin(buffer, info, contents);
	lazy.begin_render_pass(buffer, &other, contents);
	lazy_clear_if_used(buffer);
}

static VKAPI_ATTR void VKAPI_CALL
lazy_begin_render_pass2(VkCommandBuffer buffer, const VkRenderPassBeginInfo *info, const VkSubpassBeginInfo *subpass)
{
	VkRenderPassBeginInfo other = *info;
	other.renderPass = lazy_begin(buffer, info, subpass->contents);
	lazy.begin_render_pass2(buffer, &other, subpass);
	lazy_clear_if_used(buffer);
}

/*!
 * A subpass whose commands come from secondary command buffers takes no clear from here. If the
 * owed clear's attachment is in this subpass it goes in now; if it only comes with the next one
 * it cannot be given any more: that one pass keeps its depth buffer as it was, and no later pass
 * begins without its clear.
 */
static void
lazy_next(VkCommandBuffer buffer, VkSubpassContents contents, bool before)
{
	pthread_mutex_lock(&lock);
	struct recording *r = lazy_find_recording(buffer);
	if (r != NULL && r->in_pass) {
		if (before && contents != VK_SUBPASS_CONTENTS_INLINE) {
			r->depth_pipeline = true;
			lazy.off = lazy.off || r->subpass >= 31 || (r->with_depth >> r->subpass & 1) == 0;
		} else if (!before) {
			r->subpass++;
		}
	}
	pthread_mutex_unlock(&lock);
	if (before || contents == VK_SUBPASS_CONTENTS_INLINE) {
		lazy_clear_if_used(buffer);
	}
}

static VKAPI_ATTR void VKAPI_CALL
lazy_next_subpass(VkCommandBuffer buffer, VkSubpassContents contents)
{
	lazy_next(buffer, contents, true);
	lazy.next_subpass(buffer, contents);
	lazy_next(buffer, contents, false);
}

static VKAPI_ATTR void VKAPI_CALL
lazy_next_subpass2(VkCommandBuffer buffer, const VkSubpassBeginInfo *begin, const VkSubpassEndInfo *end)
{
	lazy_next(buffer, begin->contents, true);
	lazy.next_subpass2(buffer, begin, end);
	lazy_next(buffer, begin->contents, false);
}

static void
lazy_end(VkCommandBuffer buffer)
{
	pthread_mutex_lock(&lock);
	struct recording *r = lazy_find_recording(buffer);
	if (r != NULL) {
		r->in_pass = false;
	}
	pthread_mutex_unlock(&lock);
}

static VKAPI_ATTR void VKAPI_CALL
lazy_end_render_pass(VkCommandBuffer buffer)
{
	lazy_end(buffer);
	lazy.end_render_pass(buffer);
}

static VKAPI_ATTR void VKAPI_CALL
lazy_end_render_pass2(VkCommandBuffer buffer, const VkSubpassEndInfo *end)
{
	lazy_end(buffer);
	lazy.end_render_pass2(buffer, end);
}

static VKAPI_ATTR void VKAPI_CALL
lazy_bind_pipeline(VkCommandBuffer buffer, VkPipelineBindPoint point, VkPipeline pipeline)
{
	if (point == VK_PIPELINE_BIND_POINT_GRAPHICS) {
		pthread_mutex_lock(&lock);
		struct recording *r = lazy_find_recording(buffer);
		bool plain = false;
		for (int k = 0; k < MAX_PLAIN_PIPELINES && !plain; k++) {
			plain = lazy.plain[k] == pipeline;
		}
		if (r != NULL) {
			r->depth_pipeline = !plain;
		}
		pthread_mutex_unlock(&lock);
		lazy_clear_if_used(buffer);
	}
	lazy.bind_pipeline(buffer, point, pipeline);
}

//! What the secondary command buffers draw with is not seen here: they may use depth.
static VKAPI_ATTR void VKAPI_CALL
lazy_execute_commands(VkCommandBuffer buffer, uint32_t count, const VkCommandBuffer *buffers)
{
	pthread_mutex_lock(&lock);
	struct recording *r = lazy_find_recording(buffer);
	if (r != NULL) {
		r->depth_pipeline = true;
	}
	pthread_mutex_unlock(&lock);
	lazy_clear_if_used(buffer);
	lazy.execute_commands(buffer, count, buffers);
}

static PFN_vkVoidFunction
lazy_next_or(PFN_vkGetDeviceProcAddr next, VkDevice device, const char *name, const char *other)
{
	PFN_vkVoidFunction function = next(device, name);
	return function != NULL || other == NULL ? function : next(device, other);
}

//! The first device of a compositor that asks for it; every entry point or none.
static void
lazy_start(VkDevice device, PFN_vkGetDeviceProcAddr next)
{
	if (!lazy_wanted() || lazy.device != VK_NULL_HANDLE) {
		return;
	}
	memset(&lazy, 0, sizeof(lazy));
#define NEXT(field, type, name, other) lazy.field = (type)lazy_next_or(next, device, name, other)
	NEXT(create_render_pass2, PFN_vkCreateRenderPass2, "vkCreateRenderPass2", "vkCreateRenderPass2KHR");
	NEXT(destroy_render_pass, PFN_vkDestroyRenderPass, "vkDestroyRenderPass", NULL);
	NEXT(create_graphics_pipelines, PFN_vkCreateGraphicsPipelines, "vkCreateGraphicsPipelines", NULL);
	NEXT(destroy_pipeline, PFN_vkDestroyPipeline, "vkDestroyPipeline", NULL);
	NEXT(create_framebuffer, PFN_vkCreateFramebuffer, "vkCreateFramebuffer", NULL);
	NEXT(destroy_framebuffer, PFN_vkDestroyFramebuffer, "vkDestroyFramebuffer", NULL);
	NEXT(begin_command_buffer, PFN_vkBeginCommandBuffer, "vkBeginCommandBuffer", NULL);
	NEXT(end_command_buffer, PFN_vkEndCommandBuffer, "vkEndCommandBuffer", NULL);
	NEXT(begin_render_pass, PFN_vkCmdBeginRenderPass, "vkCmdBeginRenderPass", NULL);
	NEXT(begin_render_pass2, PFN_vkCmdBeginRenderPass2, "vkCmdBeginRenderPass2", "vkCmdBeginRenderPass2KHR");
	NEXT(next_subpass, PFN_vkCmdNextSubpass, "vkCmdNextSubpass", NULL);
	NEXT(next_subpass2, PFN_vkCmdNextSubpass2, "vkCmdNextSubpass2", "vkCmdNextSubpass2KHR");
	NEXT(end_render_pass, PFN_vkCmdEndRenderPass, "vkCmdEndRenderPass", NULL);
	NEXT(end_render_pass2, PFN_vkCmdEndRenderPass2, "vkCmdEndRenderPass2", "vkCmdEndRenderPass2KHR");
	NEXT(bind_pipeline, PFN_vkCmdBindPipeline, "vkCmdBindPipeline", NULL);
	NEXT(execute_commands, PFN_vkCmdExecuteCommands, "vkCmdExecuteCommands", NULL);
	NEXT(clear_attachments, PFN_vkCmdClearAttachments, "vkCmdClearAttachments", NULL);
#undef NEXT
	// Passes made by vkCreateRenderPass are not known here and begin as asked, through either begin.
	if (lazy.create_render_pass2 != NULL && lazy.begin_render_pass2 != NULL && lazy.next_subpass2 != NULL &&
	    lazy.end_render_pass2 != NULL) {
		lazy.device = device;
	}
}

static PFN_vkVoidFunction
lazy_function(VkDevice device, const char *name)
{
	static const struct
	{
		const char *name;
		PFN_vkVoidFunction function;
	} functions[] = {
	    {"vkCreateRenderPass2", (PFN_vkVoidFunction)lazy_create_render_pass2},
	    {"vkCreateRenderPass2KHR", (PFN_vkVoidFunction)lazy_create_render_pass2},
	    {"vkDestroyRenderPass", (PFN_vkVoidFunction)lazy_destroy_render_pass},
	    {"vkCreateGraphicsPipelines", (PFN_vkVoidFunction)lazy_create_graphics_pipelines},
	    {"vkDestroyPipeline", (PFN_vkVoidFunction)lazy_destroy_pipeline},
	    {"vkCreateFramebuffer", (PFN_vkVoidFunction)lazy_create_framebuffer},
	    {"vkDestroyFramebuffer", (PFN_vkVoidFunction)lazy_destroy_framebuffer},
	    {"vkBeginCommandBuffer", (PFN_vkVoidFunction)lazy_begin_command_buffer},
	    {"vkEndCommandBuffer", (PFN_vkVoidFunction)lazy_end_command_buffer},
	    {"vkCmdBeginRenderPass", (PFN_vkVoidFunction)lazy_begin_render_pass},
	    {"vkCmdBeginRenderPass2", (PFN_vkVoidFunction)lazy_begin_render_pass2},
	    {"vkCmdBeginRenderPass2KHR", (PFN_vkVoidFunction)lazy_begin_render_pass2},
	    {"vkCmdNextSubpass", (PFN_vkVoidFunction)lazy_next_subpass},
	    {"vkCmdNextSubpass2", (PFN_vkVoidFunction)lazy_next_subpass2},
	    {"vkCmdNextSubpass2KHR", (PFN_vkVoidFunction)lazy_next_subpass2},
	    {"vkCmdEndRenderPass", (PFN_vkVoidFunction)lazy_end_render_pass},
	    {"vkCmdEndRenderPass2", (PFN_vkVoidFunction)lazy_end_render_pass2},
	    {"vkCmdEndRenderPass2KHR", (PFN_vkVoidFunction)lazy_end_render_pass2},
	    {"vkCmdBindPipeline", (PFN_vkVoidFunction)lazy_bind_pipeline},
	    {"vkCmdExecuteCommands", (PFN_vkVoidFunction)lazy_execute_commands},
	};
	pthread_mutex_lock(&lock);
	bool ours = device != VK_NULL_HANDLE && lazy.device == device;
	pthread_mutex_unlock(&lock);
	for (size_t i = 0; ours && i < sizeof(functions) / sizeof(functions[0]); i++) {
		if (strcmp(name, functions[i].name) == 0) {
			return functions[i].function;
		}
	}
	return NULL;
}

static VKAPI_ATTR VkResult VKAPI_CALL
create_instance(const VkInstanceCreateInfo *create_info, const VkAllocationCallbacks *allocator, VkInstance *instance)
{
	VkLayerInstanceCreateInfo *chain = (VkLayerInstanceCreateInfo *)create_info->pNext;
	while (chain != NULL && !(chain->sType == VK_STRUCTURE_TYPE_LOADER_INSTANCE_CREATE_INFO &&
	                          chain->function == VK_LAYER_LINK_INFO)) {
		chain = (VkLayerInstanceCreateInfo *)chain->pNext;
	}
	if (chain == NULL) {
		return VK_ERROR_INITIALIZATION_FAILED;
	}
	PFN_vkGetInstanceProcAddr next = chain->u.pLayerInfo->pfnNextGetInstanceProcAddr;
	PFN_vkCreateInstance next_create = (PFN_vkCreateInstance)next(VK_NULL_HANDLE, "vkCreateInstance");
	chain->u.pLayerInfo = chain->u.pLayerInfo->pNext;
	if (next_create == NULL) {
		return VK_ERROR_INITIALIZATION_FAILED;
	}
	pthread_mutex_lock(&lock);
	next_get_instance_proc_addr = next;
	pthread_mutex_unlock(&lock);
	return next_create(create_info, allocator, instance);
}

static VKAPI_ATTR VkResult VKAPI_CALL
create_device(VkPhysicalDevice physical_device,
              const VkDeviceCreateInfo *create_info,
              const VkAllocationCallbacks *allocator,
              VkDevice *device)
{
	VkLayerDeviceCreateInfo *chain = (VkLayerDeviceCreateInfo *)create_info->pNext;
	while (chain != NULL && !(chain->sType == VK_STRUCTURE_TYPE_LOADER_DEVICE_CREATE_INFO &&
	                          chain->function == VK_LAYER_LINK_INFO)) {
		chain = (VkLayerDeviceCreateInfo *)chain->pNext;
	}
	if (chain == NULL) {
		return VK_ERROR_INITIALIZATION_FAILED;
	}
	PFN_vkGetInstanceProcAddr next_instance = chain->u.pLayerInfo->pfnNextGetInstanceProcAddr;
	PFN_vkGetDeviceProcAddr next_device = chain->u.pLayerInfo->pfnNextGetDeviceProcAddr;
	PFN_vkCreateDevice next_create = (PFN_vkCreateDevice)next_instance(VK_NULL_HANDLE, "vkCreateDevice");
	chain->u.pLayerInfo = chain->u.pLayerInfo->pNext;
	if (next_create == NULL) {
		return VK_ERROR_INITIALIZATION_FAILED;
	}
	VkResult result = next_create(physical_device, create_info, allocator, device);
	if (result != VK_SUCCESS) {
		return result;
	}
	pthread_mutex_lock(&lock);
	struct device *d = find_device(VK_NULL_HANDLE);
	if (d != NULL) {
		d->handle = *device;
		d->next_get_device_proc_addr = next_device;
		d->next_create_swapchain = (PFN_vkCreateSwapchainKHR)next_device(*device, "vkCreateSwapchainKHR");
		d->next_wait_for_present = (PFN_vkWaitForPresentKHR)next_device(*device, "vkWaitForPresentKHR");
		d->next_wait_for_present2 = (PFN_vkWaitForPresent2KHR)next_device(*device, "vkWaitForPresent2KHR");
		d->next_get_counter = (PFN_vkGetSwapchainCounterEXT)next_device(*device, "vkGetSwapchainCounterEXT");
	}
	lazy_start(*device, next_device);
	pthread_mutex_unlock(&lock);
	return VK_SUCCESS;
}

static VKAPI_ATTR void VKAPI_CALL
destroy_device(VkDevice device, const VkAllocationCallbacks *allocator)
{
	pthread_mutex_lock(&lock);
	struct device *d = find_device(device);
	PFN_vkDestroyDevice next = NULL;
	if (d != NULL) {
		next = (PFN_vkDestroyDevice)d->next_get_device_proc_addr(device, "vkDestroyDevice");
		if (d->published) {
			lead_publish(false);
		}
		memset(d, 0, sizeof(*d));
	}
	if (device != VK_NULL_HANDLE && lazy.device == device) {
		memset(&lazy, 0, sizeof(lazy));
	}
	pthread_mutex_unlock(&lock);
	if (next != NULL) {
		next(device, allocator);
	}
}

static VKAPI_ATTR PFN_vkVoidFunction VKAPI_CALL get_device_proc_addr(VkDevice device, const char *name);

static VKAPI_ATTR PFN_vkVoidFunction VKAPI_CALL
get_instance_proc_addr(VkInstance instance, const char *name)
{
	if (strcmp(name, "vkGetInstanceProcAddr") == 0) {
		return (PFN_vkVoidFunction)get_instance_proc_addr;
	}
	if (strcmp(name, "vkCreateInstance") == 0) {
		return (PFN_vkVoidFunction)create_instance;
	}
	if (strcmp(name, "vkCreateDevice") == 0) {
		return (PFN_vkVoidFunction)create_device;
	}
	if (strcmp(name, "vkGetDeviceProcAddr") == 0) {
		return (PFN_vkVoidFunction)get_device_proc_addr;
	}
	pthread_mutex_lock(&lock);
	PFN_vkGetInstanceProcAddr next = next_get_instance_proc_addr;
	pthread_mutex_unlock(&lock);
	return next != NULL ? next(instance, name) : NULL;
}

static VKAPI_ATTR PFN_vkVoidFunction VKAPI_CALL
get_device_proc_addr(VkDevice device, const char *name)
{
	if (strcmp(name, "vkGetDeviceProcAddr") == 0) {
		return (PFN_vkVoidFunction)get_device_proc_addr;
	}
	if (strcmp(name, "vkDestroyDevice") == 0) {
		return (PFN_vkVoidFunction)destroy_device;
	}
	pthread_mutex_lock(&lock);
	const struct device *d = find_device(device);
	PFN_vkGetDeviceProcAddr next = d != NULL ? d->next_get_device_proc_addr : NULL;
	bool has_swapchain = d != NULL && d->next_create_swapchain != NULL;
	bool has_wait = d != NULL && d->next_wait_for_present != NULL;
	bool has_wait2 = d != NULL && d->next_wait_for_present2 != NULL;
	bool has_counter = d != NULL && d->next_get_counter != NULL;
	pthread_mutex_unlock(&lock);
	PFN_vkVoidFunction lazy_ours = lazy_function(device, name);
	if (lazy_ours != NULL && next != NULL && next(device, name) != NULL) {
		return lazy_ours;
	}
	if (strcmp(name, "vkCreateSwapchainKHR") == 0 && has_swapchain) {
		return (PFN_vkVoidFunction)create_swapchain;
	}
	if (frames_ahead() > 0) {
		if (strcmp(name, "vkWaitForPresentKHR") == 0 && has_wait) {
			return (PFN_vkVoidFunction)wait_for_present;
		}
		if (strcmp(name, "vkWaitForPresent2KHR") == 0 && has_wait2) {
			return (PFN_vkVoidFunction)wait_for_present2;
		}
		if (strcmp(name, "vkGetSwapchainCounterEXT") == 0 && has_counter) {
			return (PFN_vkVoidFunction)get_counter;
		}
	}
	return next != NULL ? next(device, name) : NULL;
}

EXPORT VKAPI_ATTR VkResult VKAPI_CALL
pico4_swapchain_usage_negotiate(VkNegotiateLayerInterface *version)
{
	if (version->sType != LAYER_NEGOTIATE_INTERFACE_STRUCT || version->loaderLayerInterfaceVersion < 2) {
		return VK_ERROR_INITIALIZATION_FAILED;
	}
	version->loaderLayerInterfaceVersion = 2;
	version->pfnGetInstanceProcAddr = get_instance_proc_addr;
	version->pfnGetDeviceProcAddr = get_device_proc_addr;
	version->pfnGetPhysicalDeviceProcAddr = NULL;
	return VK_SUCCESS;
}
