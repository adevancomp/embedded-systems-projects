/* SPDX-License-Identifier: Apache-2.0 */
#include "ntn_lib.h"
#include "common/app_common.h"

#include <ctype.h>
#include <errno.h>
#include <limits.h>
#include <math.h>
#include <modem/at_monitor.h>
#include <modem/at_parser.h>
#include <nrf_modem_at.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/atomic.h>

LOG_MODULE_REGISTER(ntn_lib, LOG_LEVEL_INF);

static void network_error_notification(const char *notification)
{
	/* Diagnostic only; modem commands and state changes stay in the NTN thread. */
	LOG_WRN("Network rejection detail: %s", notification);
}

AT_MONITOR(ntn_network_error_monitor, "+CNEC", network_error_notification);

struct modem_event {
	enum lte_lc_evt_type type;
	int value;
};

K_MSGQ_DEFINE(ntn_commands, sizeof(struct ntn_cmd_msg), 2, 4);
K_MSGQ_DEFINE(ntn_events, sizeof(struct modem_event), 16, 4);
K_SEM_DEFINE(ntn_wakeup, 0, 1);
K_THREAD_STACK_DEFINE(ntn_stack, CONFIG_APP_NTN_STACK_SIZE);

static struct k_thread ntn_thread;
static struct ntn_context context;
static atomic_t initialized;
static atomic_t accepting_events;
static atomic_t dropped_events;
static atomic_t dropped_commands;
/* Only the owner thread uses the AT response buffer. */
static char at_response[1024];

static void command_listener(const struct zbus_channel *channel);
ZBUS_LISTENER_DEFINE(ntn_commands_listener, command_listener);
ZBUS_CHAN_DEFINE(NTN_CMD_CHAN, struct ntn_cmd_msg, NULL, NULL,
		 ZBUS_OBSERVERS(ntn_commands_listener), ZBUS_MSG_INIT(0));
ZBUS_CHAN_DEFINE(NTN_CHAN, struct ntn_msg, NULL, NULL,
		 ZBUS_OBSERVERS_EMPTY, ZBUS_MSG_INIT(0));

static const struct smf_state states[] = {
	[NTN_STATE_IDLE] = SMF_CREATE_STATE(ntn_idle_entry, ntn_idle_run, NULL, NULL, NULL),
	[NTN_STATE_ATTACHING] = SMF_CREATE_STATE(ntn_attaching_entry, ntn_attaching_run,
					       NULL, NULL, NULL),
	[NTN_STATE_RETRY_WAIT] = SMF_CREATE_STATE(ntn_retry_entry, ntn_retry_run,
					       NULL, NULL, NULL),
	[NTN_STATE_CONNECTED] = SMF_CREATE_STATE(ntn_connected_entry, ntn_connected_run,
					      NULL, NULL, NULL),
	[NTN_STATE_FAILED] = SMF_CREATE_STATE(ntn_failed_entry, ntn_failed_run, NULL, NULL, NULL),
};

static void command_listener(const struct zbus_channel *channel)
{
	/* Zbus listeners run in the publisher context; never perform modem I/O here. */
	if (k_msgq_put(&ntn_commands, zbus_chan_const_msg(channel), K_NO_WAIT) != 0) {
		atomic_inc(&dropped_commands);
	}
	k_sem_give(&ntn_wakeup);
}

static void modem_callback(const struct lte_lc_evt *const event)
{
	if (!atomic_get(&accepting_events)) {
		return;
	}
	struct modem_event copy = { .type = event->type };

	switch (event->type) {
	case LTE_LC_EVT_NW_REG_STATUS:
		copy.value = event->nw_reg_status;
		break;
	case LTE_LC_EVT_RRC_UPDATE:
		copy.value = event->rrc_mode;
		break;
	default:
		return;
	}
	if (k_msgq_put(&ntn_events, &copy, K_NO_WAIT) != 0) {
		atomic_inc(&dropped_events);
	}
	k_sem_give(&ntn_wakeup);
}

static int run_at(const char *command)
{
	at_response[0] = '\0';
	/* This API is printf-like: keep '%' characters literal using "%s". */
	int err = nrf_modem_at_cmd(at_response, sizeof(at_response), "%s", command);

	at_response[sizeof(at_response) - 1] = '\0';
	if (err != 0) {
		LOG_ERR("%s failed: raw=%d response=%s", command, err, at_response);
		return err < 0 ? err : -EIO;
	}
	LOG_INF("%s -> %s", command, at_response);
	return 0;
}

static bool registered(const struct ntn_context *ctx)
{
	return ctx->registration == LTE_LC_NW_REG_REGISTERED_HOME ||
	       ctx->registration == LTE_LC_NW_REG_REGISTERED_ROAMING;
}

static void notify(struct ntn_context *ctx, enum ntn_event_type type, uint32_t request_id,
		   int error)
{
	const int64_t now = k_uptime_get();
	const struct ntn_msg message = {
		.type = type, .request_id = request_id, .attempt = ctx->attempt, .error = error,
		.elapsed_ms = now - ctx->started_ms, .attach_ms = ctx->attach_ms,
		.connected_ms = ctx->state == NTN_STATE_CONNECTED ? now - ctx->registered_ms : 0,
		.registration = ctx->registration, .act = ctx->act, .rrc = ctx->rrc,
	};
	int err;
	bool warned = false;

	/* Keep state changes until main can receive them; periodic status may coalesce. */
	do {
		err = zbus_chan_pub(&NTN_CHAN, &message, PUB_TIMEOUT);
		if (err == 0 || type == NTN_STATUS) {
			return;
		}
		if (!warned) {
			LOG_WRN("NTN event pending for request=%u: %d", request_id, err);
			warned = true;
		}
		k_sleep(K_MSEC(100));
	} while (true);
}

static bool valid_position(const struct nrf_modem_gnss_pvt_data_frame *pvt)
{
	return (pvt->flags & NRF_MODEM_GNSS_PVT_FLAG_FIX_VALID) &&
	       isfinite(pvt->latitude) && isfinite(pvt->longitude) &&
	       isfinite(pvt->altitude) && isfinite(pvt->accuracy) &&
	       pvt->latitude >= -90.0 && pvt->latitude <= 90.0 &&
	       pvt->longitude >= -180.0 && pvt->longitude <= 180.0 &&
	       pvt->accuracy >= 0.0f && pvt->accuracy < (float)INT_MAX;
}

static int set_position(const struct nrf_modem_gnss_pvt_data_frame *pvt)
{
	if (!valid_position(pvt)) {
		return -EINVAL;
	}
	uint32_t accuracy = (uint32_t)pvt->accuracy;
	if ((float)accuracy < pvt->accuracy) {
		accuracy++;
	}
	char command[160];
	int size = snprintf(command, sizeof(command),
		"AT%%LOCATION=2,\"%.6f\",\"%.6f\",\"%.1f\",%u,0",
		pvt->latitude, pvt->longitude, (double)pvt->altitude, MAX(accuracy, 1U));
	if (size < 0 || size >= sizeof(command)) {
		return -EMSGSIZE;
	}
	/* Validity 0 is intentional: stationary GEO test, no expiry timer. */
	return run_at(command);
}

static int validate_provider(void)
{
	const char *apn = CONFIG_APP_NTN_APN;
	const char *plmn = CONFIG_APP_NTN_PLMN;
	if (strlen(apn) > 100 || (plmn[0] != '\0' && strlen(plmn) != 5 && strlen(plmn) != 6)) {
		return -EINVAL;
	}
	for (const char *p = apn; *p != '\0'; ++p) {
		if (!isalnum((unsigned char)*p) && *p != '-' && *p != '.') {
			return -EINVAL;
		}
	}
	for (const char *p = plmn; *p != '\0'; ++p) {
		if (!isdigit((unsigned char)*p)) {
			return -EINVAL;
		}
	}
	return 0;
}

static int prepare_modem(struct ntn_context *ctx)
{
	char command[160];
	int err = validate_provider();
	if (err != 0 || !valid_position(&ctx->command.pvt)) {
		return -EINVAL;
	}
	atomic_clear(&accepting_events);
	err = run_at("AT+CFUN=4");
	if (err != 0) {
		return err;
	}
	err = run_at("AT+CGMR");
	if (err != 0) {
		return err;
	}
	if (strstr(at_response, "nrf9151-ntn") == NULL) {
		LOG_ERR("Install mfw_nrf9151-ntn on an NTN-capable SMA DK before this example");
		return -ENOTSUP;
	}
	/* NTN-only mode from the Nordic GEO guide; LTE-M and TN NB-IoT are disabled. */
	err = run_at("AT%XSYSTEMMODE=0,0,0,0,1");
	if (err != 0) {
		return err;
	}
	snprintf(command, sizeof(command), "AT%%XBANDLOCK=2,,\"%d\"", CONFIG_APP_NTN_BAND);
	err = run_at(command);
	if (err != 0) {
		return err;
	}
	(void)run_at("AT%XSYSTEMMODE?");
	(void)run_at("AT%XBANDLOCK?");
	/* Bind the physical SIM and the default PDN (CID 0) to NTN only. */
	err = run_at("AT%CELLULARPRFL=2,0,4,0");
	if (err != 0) {
		return err;
	}
	err = run_at("AT+CFUN=41");
	if (err != 0) {
		return err;
	}
	/* Allow UICC startup before reading the ICCID. */
	k_sleep(K_MSEC(CONFIG_APP_SIM_READY_DELAY_MS));
	(void)run_at("AT%XICCID");
	snprintf(command, sizeof(command), "AT+CGDCONT=0,\"IP\",\"%s\"", CONFIG_APP_NTN_APN);
	err = run_at(command);
	if (err != 0) {
		return err;
	}
	err = set_position(&ctx->command.pvt);
	if (err != 0) {
		return err;
	}
	if (CONFIG_APP_NTN_PLMN[0] != '\0') {
		snprintf(command, sizeof(command), "AT+COPS=1,2,\"%s\",14", CONFIG_APP_NTN_PLMN);
	} else {
		snprintf(command, sizeof(command), "AT+COPS=0");
	}
	err = run_at(command);
	if (err != 0) {
		return err;
	}
	const char *const notifications[] = { "AT+CEREG=5", "AT+CSCON=3", "AT+CNEC=24" };
	for (size_t i = 0; i < ARRAY_SIZE(notifications); ++i) {
		err = run_at(notifications[i]);
		if (err != 0) {
			return err;
		}
	}
	return 0;
}

static int read_registration(struct ntn_context *ctx)
{
	int err = run_at("AT+CEREG?");
	if (err != 0) {
		return err;
	}
	struct at_parser parser;
	int status;
	int act = 0;
	err = at_parser_init(&parser, at_response);
	if (err == 0) {
		/* Read response: +CEREG: <n>,<stat>,<tac>,<ci>,<AcT>,... */
		err = at_parser_num_get(&parser, 2, &status);
	}
	if (err != 0) {
		return -EBADMSG;
	}
	(void)at_parser_num_get(&parser, 5, &act);
	ctx->registration = status;
	ctx->act = act;
	return 0;
}

static void log_diagnostics(void)
{
	const char *const commands[] = {
		"AT+COPS?", "AT+CGDCONT?", "AT+CGPADDR=0", "AT%XMONITOR",
	};
	for (size_t i = 0; i < ARRAY_SIZE(commands); ++i) {
		(void)run_at(commands[i]);
	}
}

static void fail(struct ntn_context *ctx, int error)
{
	ctx->error = error;
	smf_set_state(SMF_CTX(ctx), &states[NTN_STATE_FAILED]);
}

static void accept_request(struct ntn_context *ctx)
{
	ctx->request_id = ctx->command.request_id;
	ctx->attempt = 0;
	ctx->started_ms = k_uptime_get();
	ctx->registration = LTE_LC_NW_REG_NOT_REGISTERED;
	ctx->act = 0;
	ctx->rrc = LTE_LC_RRC_MODE_IDLE;
	ctx->attach_ms = 0;
	ctx->registered_ms = 0;
	ctx->error = 0;
	ctx->resume_search = false;
	if (ctx->command.type != NTN_CMD_CONNECT || !valid_position(&ctx->command.pvt)) {
		fail(ctx, -EINVAL);
		return;
	}
	smf_set_state(SMF_CTX(ctx), &states[NTN_STATE_ATTACHING]);
}

static void reject_busy(struct ntn_context *ctx)
{
	/* Do not overwrite the active fix with an unrelated command. */
	LOG_WRN("NTN busy; command request=%u ignored (active=%u)",
		ctx->command.request_id, ctx->request_id);
}

void ntn_idle_entry(void *object)
{
	struct ntn_context *ctx = object;
	ctx->state = NTN_STATE_IDLE;
	LOG_INF("NTN IDLE: waiting for a GNSS fix from main");
}

enum smf_state_result ntn_idle_run(void *object)
{
	struct ntn_context *ctx = object;
	if (ctx->input == NTN_INPUT_COMMAND) {
		accept_request(ctx);
	}
	return SMF_EVENT_HANDLED;
}

void ntn_attaching_entry(void *object)
{
	struct ntn_context *ctx = object;
	ctx->state = NTN_STATE_ATTACHING;
	ctx->attempt++;
	ctx->attach_ms = 0;
	ctx->registered_ms = 0;
	ctx->error = 0;
	ctx->rrc = LTE_LC_RRC_MODE_IDLE;
	if (!ctx->resume_search) {
		ctx->registration = LTE_LC_NW_REG_NOT_REGISTERED;
		ctx->act = 0;
		ctx->error = prepare_modem(ctx);
		if (ctx->error != 0) {
			return;
		}
		k_msgq_purge(&ntn_events);
		atomic_set(&accepting_events, 1);
	}
	ctx->attempt_started_ms = k_uptime_get();
	ctx->deadline_ms = ctx->attempt_started_ms + CONFIG_APP_NTN_ATTACH_TIMEOUT_SECONDS * 1000LL;
	ctx->next_status_ms = ctx->attempt_started_ms + CONFIG_APP_NTN_STATUS_INTERVAL_SECONDS * 1000LL;
	if (!ctx->resume_search) {
		ctx->error = run_at("AT+CFUN=1");
	}
	LOG_INF("NTN attempt=%u B%d; %s, search window=%d s", ctx->attempt,
		CONFIG_APP_NTN_BAND, ctx->resume_search ? "modem re-registering" : "attach requested",
		CONFIG_APP_NTN_ATTACH_TIMEOUT_SECONDS);
	ctx->resume_search = false;
	if (ctx->error == 0) {
		notify(ctx, NTN_SEARCHING, ctx->request_id, 0);
	}
}

static void poll_search(struct ntn_context *ctx)
{
	int err = read_registration(ctx);
	ctx->next_status_ms = k_uptime_get() + CONFIG_APP_NTN_STATUS_INTERVAL_SECONDS * 1000LL;
	if (err != 0) {
		LOG_WRN("Cannot confirm registration: %d; search deadline still applies", err);
		return;
	}
	if (registered(ctx)) {
		if (ctx->act != LTE_LC_LTE_MODE_NTN_NBIOT) {
			LOG_ERR("Unexpected AcT=%d: only NTN NB-IoT (14) is accepted", ctx->act);
			fail(ctx, -EPROTONOSUPPORT);
			return;
		}
		ctx->registered_ms = k_uptime_get();
		ctx->attach_ms = ctx->registered_ms - ctx->attempt_started_ms;
		smf_set_state(SMF_CTX(ctx), &states[NTN_STATE_CONNECTED]);
	} else if (ctx->registration == LTE_LC_NW_REG_REGISTRATION_DENIED ||
		   ctx->registration == LTE_LC_NW_REG_UICC_FAIL) {
		/* Respect network rejection/backoff; require correcting the SIM or subscription. */
		fail(ctx, ctx->registration == LTE_LC_NW_REG_UICC_FAIL ? -ENODEV : -EACCES);
	} else {
		LOG_INF("NTN search: attempt=%u CEREG=%d (2=searching,4=unknown,91=no cell) "
			"elapsed=%lld ms", ctx->attempt, ctx->registration,
			(long long)(k_uptime_get() - ctx->attempt_started_ms));
	}
}

enum smf_state_result ntn_attaching_run(void *object)
{
	struct ntn_context *ctx = object;
	if (ctx->error != 0) {
		fail(ctx, ctx->error);
	} else if (ctx->input == NTN_INPUT_COMMAND) {
		reject_busy(ctx);
	} else if (ctx->input == NTN_INPUT_POLL || ctx->input == NTN_INPUT_TIMEOUT) {
		/* Confirm current modem state before declaring a timeout or accepting an old URC. */
		poll_search(ctx);
		if (ctx->state == NTN_STATE_ATTACHING && k_uptime_get() >= ctx->deadline_ms) {
			ctx->error = -ETIMEDOUT;
			smf_set_state(SMF_CTX(ctx), &states[NTN_STATE_RETRY_WAIT]);
		}
	}
	return SMF_EVENT_HANDLED;
}

void ntn_retry_entry(void *object)
{
	struct ntn_context *ctx = object;
	ctx->state = NTN_STATE_RETRY_WAIT;
	atomic_clear(&accepting_events);
	ctx->error = run_at("AT+CFUN=4");
	ctx->deadline_ms = k_uptime_get() + CONFIG_APP_NTN_RETRY_DELAY_SECONDS * 1000LL;
	if (ctx->error == 0) {
		LOG_WRN("NTN search timed out; retry in %d s using the same stationary fix",
			CONFIG_APP_NTN_RETRY_DELAY_SECONDS);
		notify(ctx, NTN_RETRY_WAIT, ctx->request_id, -ETIMEDOUT);
	}
}

enum smf_state_result ntn_retry_run(void *object)
{
	struct ntn_context *ctx = object;
	if (ctx->error != 0) {
		fail(ctx, ctx->error);
	} else if (ctx->input == NTN_INPUT_COMMAND) {
		reject_busy(ctx);
	} else if (ctx->input == NTN_INPUT_TIMEOUT) {
		smf_set_state(SMF_CTX(ctx), &states[NTN_STATE_ATTACHING]);
	}
	return SMF_EVENT_HANDLED;
}

void ntn_connected_entry(void *object)
{
	struct ntn_context *ctx = object;
	ctx->state = NTN_STATE_CONNECTED;
	notify(ctx, NTN_CONNECTED, ctx->request_id, 0);
	log_diagnostics();
	ctx->next_status_ms = k_uptime_get() + CONFIG_APP_NTN_STATUS_INTERVAL_SECONDS * 1000LL;
	LOG_INF("Registered NTN AcT=14; attach=%lld ms total=%lld ms; no UDP packets sent",
		(long long)ctx->attach_ms, (long long)(k_uptime_get() - ctx->started_ms));
}

enum smf_state_result ntn_connected_run(void *object)
{
	struct ntn_context *ctx = object;
	if (ctx->input == NTN_INPUT_COMMAND) {
		reject_busy(ctx);
	} else if (ctx->input == NTN_INPUT_POLL) {
		int err = read_registration(ctx);
		if (err != 0) {
			/* Avoid retaining a success indication when the modem cannot be queried. */
			fail(ctx, err);
			return SMF_EVENT_HANDLED;
		}
		if (ctx->registration == LTE_LC_NW_REG_REGISTRATION_DENIED ||
		    ctx->registration == LTE_LC_NW_REG_UICC_FAIL) {
			fail(ctx, ctx->registration == LTE_LC_NW_REG_UICC_FAIL ? -ENODEV : -EACCES);
		} else if (!registered(ctx)) {
			ctx->resume_search = true;
			smf_set_state(SMF_CTX(ctx), &states[NTN_STATE_ATTACHING]);
		} else if (ctx->act != LTE_LC_LTE_MODE_NTN_NBIOT) {
			fail(ctx, -EPROTONOSUPPORT);
		} else if (k_uptime_get() >= ctx->next_status_ms) {
			log_diagnostics();
			notify(ctx, NTN_STATUS, ctx->request_id, 0);
			ctx->next_status_ms = k_uptime_get() +
				CONFIG_APP_NTN_STATUS_INTERVAL_SECONDS * 1000LL;
		}
	}
	return SMF_EVENT_HANDLED;
}

void ntn_failed_entry(void *object)
{
	struct ntn_context *ctx = object;
	ctx->state = NTN_STATE_FAILED;
	atomic_clear(&accepting_events);
	int err = run_at("AT+CFUN=4");
	if (err != 0) {
		LOG_ERR("Radio shutdown failed: %d", err);
	}
	(void)run_at("AT+CEER");
	LOG_ERR("NTN stopped: error=%d CEREG=%d; check SIM/APN/firmware/coverage",
		ctx->error, ctx->registration);
	notify(ctx, NTN_ERROR, ctx->request_id, ctx->error);
}

enum smf_state_result ntn_failed_run(void *object)
{
	struct ntn_context *ctx = object;
	if (ctx->input == NTN_INPUT_COMMAND) {
		accept_request(ctx);
	}
	return SMF_EVENT_HANDLED;
}

static void thread_fn(void *p1, void *p2, void *p3)
{
	ARG_UNUSED(p1);
	ARG_UNUSED(p2);
	ARG_UNUSED(p3);
	smf_set_initial(SMF_CTX(&context), &states[NTN_STATE_IDLE]);
	while (true) {
		/* Entry actions record errors; only run actions perform further transitions. */
		if (context.error != 0 && (context.state == NTN_STATE_ATTACHING ||
					 context.state == NTN_STATE_RETRY_WAIT)) {
			context.input = NTN_INPUT_NONE;
			(void)smf_run_state(SMF_CTX(&context));
			continue;
		}
		struct ntn_cmd_msg command;
		if (k_msgq_get(&ntn_commands, &command, K_NO_WAIT) == 0) {
			if (context.state == NTN_STATE_IDLE || context.state == NTN_STATE_FAILED) {
				context.command = command;
				context.input = NTN_INPUT_COMMAND;
				(void)smf_run_state(SMF_CTX(&context));
			} else {
				LOG_WRN("Ignoring NTN command #%u while request #%u is active",
					command.request_id, context.request_id);
			}
			continue;
		}
		bool poll = false;
		struct modem_event event;
		while (k_msgq_get(&ntn_events, &event, K_NO_WAIT) == 0) {
			if (!atomic_get(&accepting_events)) {
				continue;
			}
			if (event.type == LTE_LC_EVT_NW_REG_STATUS) {
				LOG_INF("CEREG notification: %d", event.value);
				poll = true;
			} else {
				context.rrc = event.value;
				LOG_INF("RRC=%s (IDLE retains registration)",
					event.value == LTE_LC_RRC_MODE_CONNECTED ? "CONNECTED" : "IDLE");
			}
		}
		if (atomic_set(&dropped_events, 0) != 0) {
			LOG_WRN("Modem event queue overflow; re-reading current registration");
			poll = true;
		}
		if (atomic_set(&dropped_commands, 0) != 0) {
			LOG_ERR("NTN command queue overflow");
		}
		const int64_t now = k_uptime_get();
		if ((context.state == NTN_STATE_ATTACHING || context.state == NTN_STATE_RETRY_WAIT) &&
		    now >= context.deadline_ms) {
			context.input = NTN_INPUT_TIMEOUT;
			(void)smf_run_state(SMF_CTX(&context));
			continue;
		}
		if ((context.state == NTN_STATE_ATTACHING || context.state == NTN_STATE_CONNECTED) &&
		    (poll || now >= context.next_status_ms)) {
			context.input = NTN_INPUT_POLL;
			(void)smf_run_state(SMF_CTX(&context));
			continue;
		}
		k_timeout_t wait = K_FOREVER;
		if (context.state == NTN_STATE_ATTACHING) {
			wait = K_MSEC(MAX(0, MIN(context.deadline_ms, context.next_status_ms) - k_uptime_get()));
		} else if (context.state == NTN_STATE_RETRY_WAIT) {
			wait = K_MSEC(MAX(0, context.deadline_ms - k_uptime_get()));
		} else if (context.state == NTN_STATE_CONNECTED) {
			wait = K_MSEC(MAX(0, context.next_status_ms - k_uptime_get()));
		}
		(void)k_sem_take(&ntn_wakeup, wait);
	}
}

int ntn_lib_init(void)
{
	if (!atomic_cas(&initialized, 0, 1)) {
		return -EALREADY;
	}
	lte_lc_register_handler(modem_callback);
	k_thread_create(&ntn_thread, ntn_stack, K_THREAD_STACK_SIZEOF(ntn_stack),
			thread_fn, NULL, NULL, NULL, CONFIG_APP_NTN_THREAD_PRIORITY, 0, K_NO_WAIT);
	(void)k_thread_name_set(&ntn_thread, "ntn_lib");
	return 0;
}
