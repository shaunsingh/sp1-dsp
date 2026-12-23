#ifndef SP1_LINE_H
#define SP1_LINE_H

#include <stdbool.h>
#include <stddef.h>

typedef enum { SP1_LINE_MORE, SP1_LINE_READY, SP1_LINE_BAD } sp1_line_event_t;

typedef struct {
	char text[96];
	size_t pos;
	bool last_cr, discard;
} sp1_line_t;

// input went missing here, nothing up to the next terminator can be trusted
static inline void sp1_line_lost(sp1_line_t *l)
{
	l->pos = 0U;
	l->last_cr = false;
	l->discard = true;
}

static inline sp1_line_event_t sp1_line_feed(sp1_line_t *l, char c)
{
	if (c != '\r' && c != '\n') {
		l->last_cr = false;
		if (l->pos + 1U < sizeof(l->text)) l->text[l->pos++] = c;
		else l->discard = true;
		return SP1_LINE_MORE;
	}
	bool paired = c == '\n' && l->last_cr;

	l->last_cr = c == '\r';
	if (paired) return SP1_LINE_MORE;
	sp1_line_event_t event = l->discard ? SP1_LINE_BAD : SP1_LINE_READY;

	l->text[l->pos] = '\0';
	l->pos = 0U;
	l->discard = false;
	return event;
}

#endif
