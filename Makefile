PREFIX ?= /usr/local
BINDIR = $(DESTDIR)$(PREFIX)/bin
LIBDIR = $(DESTDIR)$(PREFIX)/libexec/psim2
DOCDIR = $(DESTDIR)$(PREFIX)/share/doc/psim2

.PHONY: all install
all:
	$(MAKE) -C psim2

install: all
	install -d "$(BINDIR)" "$(LIBDIR)" "$(DOCDIR)"
	install -m 755 psim2/psim2 "$(BINDIR)/psim2"
	install -m 755 tools/psim2-sumo tools/psim2scen.py "$(LIBDIR)/"
	install -m 644 tools/sumo_launcher.py tools/sumo_check.py tools/sumo-options.tsv tools/psim2net.py tools/mapmatch.py tools/signal_schedule.py "$(LIBDIR)/"
	ln -sf ../libexec/psim2/psim2-sumo "$(BINDIR)/psim2-sumo"
	ln -sf ../libexec/psim2/psim2scen.py "$(BINDIR)/psim2scen"
	install -m 644 LICENSE NOTICE "$(DOCDIR)/"
