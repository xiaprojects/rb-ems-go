export STRATUX_HOME := /opt/stratux

all: ems-power

ems-power: *.go
	go build -o ems-power


install: ems-power
	mkdir -p $(STRATUX_HOME)/bin
	mkdir -p $(STRATUX_HOME)/www/settings

	# binaries
	cp -f ems-power $(STRATUX_HOME)/bin/
	chmod 755 $(STRATUX_HOME)/bin/ems-power
	test -f $(STRATUX_HOME)/www/settings/ems-power.json || cp -f ems-power.json $(STRATUX_HOME)/www/settings
	cp ems-power.service /lib/systemd/system
	systemctl daemon-reload
	systemctl enable ems-power.service

clean:
	rm -f ems-power
