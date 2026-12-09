# By George K Oliynyk @ 2026

LIB=		libimu
SOVER=		2
OBJS=		imu.o median.o
EXAMPLE=	example
EXOBJS=		example.o
CFLAGS+=	-Wall -Werror -Wextra -Wformat=2 -Wjump-misses-init -Wlogical-op -Wpedantic -Wshadow -g -fPIC
LDLIBS=

all: ${LIB}.a ${LIB}.so.${SOVER} ${EXAMPLE}

-include .depend

depend:
	${CC} -M ${CFLAGS} *.c > .depend

${LIB}.a: ${OBJS}
	@echo $@ depends on $?
	${AR} rcs $@ ${OBJS}

${LIB}.so.${SOVER}: ${OBJS}
	@echo $@ depends on $?
	${CC} ${LDFLAGS} -shared -Wl,-soname,$@ ${OBJS} -o $@ ${LDLIBS}
	ln -sf $@ ${LIB}.so

${EXAMPLE}: ${EXOBJS} ${LIB}.a
	@echo $@ depends on $?
	${CC} ${LDFLAGS} ${EXOBJS} ${LIB}.a -o $@ ${LDLIBS}

clean:
	rm -f ${LIB}.a ${LIB}.so ${LIB}.so.${SOVER} ${EXAMPLE} ${OBJS} ${EXOBJS} .depend
