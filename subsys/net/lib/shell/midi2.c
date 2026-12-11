/*
 * Copyright (c) 2026 Titouan Christophe
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include "zephyr/audio/midi.h"
#include <stdlib.h>
#include <zephyr/logging/log.h>
LOG_MODULE_DECLARE(net_shell);

#include <zephyr/net/midi2.h>
#include "net_shell_private.h"


static inline void print_session(const struct shell *sh, const struct netmidi2_ep *ep, size_t session_num)
{
	const struct netmidi2_session *session = &ep->peers[session_num];

	if (session->state < NETMIDI2_SESSION_PENDING_INVITATION) {
		shell_print(sh, " - session %d: <Unused>", session_num);
		return;
	} else {
		const struct net_sockaddr *addr = net_sad(&session->addr);
		const struct net_sockaddr_in6 *addr6 = net_sin6(addr);
		char peer_name[NET_INET6_ADDRSTRLEN];

		const char *state_name;
		switch (session->state) {
			case NETMIDI2_SESSION_PENDING_INVITATION:
				state_name = "Invitation ongoing";
				break;
			case NETMIDI2_SESSION_AUTH_REQUIRED:
				state_name = "Invitation ongoing (auth required)";
				break;
			case NETMIDI2_SESSION_ESTABLISHED:
				state_name = "Established";
				break;
			case NETMIDI2_SESSION_PENDING_RESET:
				state_name = "Pending reset";
				break;
			case NETMIDI2_SESSION_PENDING_BYE:
				state_name = "Closing";
				break;
			default:
				state_name = "Unused";
				break;
		}

		net_addr_ntop(addr->sa_family, &addr6->sin6_addr,
			      peer_name, sizeof(peer_name));
		shell_print(sh, " - session %d <%s> peer udp://%s:%d",
			    session_num, state_name, peer_name, ntohs(addr6->sin6_port));
	}
}


static inline void print_endpoint(const struct shell *sh, const struct netmidi2_ep *ep, size_t ep_num)
{
	if (ep->name) {
		shell_print(sh, "ep %d: %s", ep_num, ep->name);
	} else {
		shell_print(sh, "ep %d: ep@%p", ep_num, ep);
	}

	for (size_t i=0; i<CONFIG_NETMIDI2_HOST_MAX_CLIENTS; i++) {
		print_session(sh, ep, i);
	}
}

static int cmd_net_midi2(const struct shell *sh, size_t argc, char *argv[])
{
	int ep_num = 0;

	STRUCT_SECTION_FOREACH(netmidi2_ep, ep) {
		print_endpoint(sh, ep, ep_num++);
	}

	return 0;
}

static inline struct midi_ump parse_ump(const struct shell *sh, size_t argc, char *argv[])
{
	struct midi_ump ump = {0};
	char *endptr;

	for (size_t i=0; i<MIN(argc, 4); i++) {
		ump.data[i] = strtoul(argv[i], &endptr, 16);
		if (endptr == argv[i]) {
			PR_WARNING("Invalid ump.data[%d] \"%s\"", i, argv[i]);
			break;
		}
	}

	return ump;
}

static inline struct netmidi2_ep *parse_ep_num(const struct shell *sh, char *ep_num)
{
	size_t total_ep;
	char *endptr;
	struct netmidi2_ep *ep;
	size_t idx = strtoul(ep_num, &endptr, 10);

	if (endptr == ep_num) {
		PR_ERROR("Invalid ep number \"%s\"\n", ep_num);
		return NULL;
	}

	STRUCT_SECTION_COUNT(netmidi2_ep, &total_ep);
	if (idx >= total_ep) {
		PR_ERROR("Enpoint number %d > %d total endpoints\n", idx, total_ep);
		return NULL;
	}

	STRUCT_SECTION_GET(netmidi2_ep, idx, &ep);
	return ep;
}

static inline struct netmidi2_session *parse_session_num(const struct shell *sh, char *sess_num, struct netmidi2_ep *ep)
{
	char *endptr;
	size_t idx = strtoul(sess_num, &endptr, 10);

	if (ep == NULL) {
		PR_ERROR("No such endpoint\n");
		return NULL;
	}

	if (endptr == sess_num) {
		PR_ERROR("Invalid session number \"%s\"\n", sess_num);
		return NULL;
	}

	if (idx >= CONFIG_NETMIDI2_HOST_MAX_CLIENTS) {
		PR_ERROR("Session number %d > %d total sessions\n", idx, CONFIG_NETMIDI2_HOST_MAX_CLIENTS);
		return NULL;
	}

	return &ep->peers[idx];
}

static int cmd_net_midi2_broadcast(const struct shell *sh, size_t argc, char *argv[])
{
	if (argc < 3) {
		PR_ERROR("USAGE: %s <ep num> <ump>\n", argv[0]);
		PR_INFO("  EXAMPLE: %s 0 2090407f\n", argv[0]);
		return -EINVAL;
	}

	struct netmidi2_ep *ep = parse_ep_num(sh, argv[1]);
	if (ep == NULL) {
		return -EINVAL;
	}

	struct midi_ump ump = parse_ump(sh, argc-2, &argv[2]);
	netmidi2_broadcast(ep, ump);

	return 0;
}

static int cmd_net_midi2_send(const struct shell *sh, size_t argc, char *argv[])
{
	if (argc < 4) {
		PR_ERROR("USAGE: %s <ep num> <session num> <ump>\n", argv[0]);
		PR_INFO("  EXAMPLE: %s 0 0 2090407f\n", argv[0]);
		return -EINVAL;
	}

	struct netmidi2_session *sess = parse_session_num(sh, argv[2], parse_ep_num(sh, argv[1]));
	if (sess == NULL) {
		return -EINVAL;
	}

	struct midi_ump ump = parse_ump(sh, argc-3, &argv[3]);
	netmidi2_send(sess, ump);

	return 0;
}

SHELL_STATIC_SUBCMD_SET_CREATE(net_cmd_midi2,
	SHELL_CMD(broadcast, NULL,
		  SHELL_HELP("Broadcast UMP to all clients", "<ep> <ump>"),
		  cmd_net_midi2_broadcast),
	SHELL_CMD(send, NULL,
		  SHELL_HELP("Send UMP to specific session", "<ep> <session> <ump>"),
		  cmd_net_midi2_send),
	SHELL_SUBCMD_SET_END
);

SHELL_SUBCMD_ADD((net), midi2, &net_cmd_midi2, "Network MIDI2.0 utilities",
		 cmd_net_midi2, 1, 0);
