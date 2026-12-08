# The component carries a copy of the emu2-data-parser library's sources:
# ESPHome compiles the files in the component's folder, but can't use the
# library from its own repository without a PlatformIO manifest.
#
# `make update-parser` fetches the library at PARSER_REF, copies its sources
# into the component, records where they came from, and stages the result.
#
#   make update-parser                          # main on GitHub
#   make update-parser PARSER_REF=v1.0          # a tag, branch or full
#                                               # (40-character) commit SHA
#   make update-parser PARSER_REPO=file:///Users/mayo/Projects/emu2-data-parser
#                                               # a local checkout (committed
#                                               # changes only)

PARSER_REPO ?= https://github.com/mayo/emu2-data-parser.git
PARSER_REF ?= main

PARSER_DIR = components/emu2_meter
PARSER_FILES = \
	emu2_log.h \
	emu2_parser.c \
	emu2_parser.h \
	emu2_tags.h \
	murmur3.c \
	murmur3.h \
	xml_parser.c \
	xml_parser.h
PARSER_VERSION = $(PARSER_DIR)/emu2_data_parser.version

# Scratch checkout, removed when done (and ignored by git).
PARSER_CHECKOUT = .emu2-data-parser

update-parser:
	rm -rf $(PARSER_CHECKOUT)
	git init -q $(PARSER_CHECKOUT)
	git -C $(PARSER_CHECKOUT) fetch -q --depth 1 '$(PARSER_REPO)' '$(PARSER_REF)'
	git -C $(PARSER_CHECKOUT) checkout -q FETCH_HEAD
	for f in $(PARSER_FILES); do cp $(PARSER_CHECKOUT)/$$f $(PARSER_DIR)/$$f || exit 1; done
	printf 'repository: %s\nref: %s\ncommit: %s\n' '$(PARSER_REPO)' '$(PARSER_REF)' \
		"$$(git -C $(PARSER_CHECKOUT) rev-parse HEAD)" > $(PARSER_VERSION)
	rm -rf $(PARSER_CHECKOUT)
	git add -- $(addprefix $(PARSER_DIR)/,$(PARSER_FILES)) $(PARSER_VERSION)
	@echo "Staged emu2-data-parser $$(sed -n 's/^commit: //p' $(PARSER_VERSION)) in $(PARSER_DIR)"

.PHONY: update-parser
