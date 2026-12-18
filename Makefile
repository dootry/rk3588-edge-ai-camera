.PHONY: all sim test hw clean

all: sim

sim:
	$(MAKE) -C app sim

test:
	$(MAKE) -C app test

hw:
	$(MAKE) -C app hw

clean:
	$(MAKE) -C app clean
