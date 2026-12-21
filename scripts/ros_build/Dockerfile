ARG BUILDER_IMAGE=set_from_outside

# Adds only the debs the builder image does not have yet, as one more layer. Squashing the whole
# image instead made every build group re-export (~2 min) and push (~3.5 min) all of it again.
FROM $BUILDER_IMAGE

# bind-mounted, not copied, so the debs do not stay in a layer
RUN --mount=type=bind,source=new_debs,target=/tmp/new_debs \
    apt-get update && apt-get --no-install-recommends -y install /tmp/new_debs/*.deb
