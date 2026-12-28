try:                                    # inside Kit: register the extension; in system python only core/ is used
    import omni.ext  # noqa: F401
except ImportError:
    pass
else:
    from .extension import MyBotsStudio, live  # noqa: F401
