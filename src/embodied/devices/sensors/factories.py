"""Camera owners for the shared service; SDKs load only for the selected driver."""


def realsense(*, options):
    from .realsense import RealSenseCamera

    return RealSenseCamera(
        options["serial"], options["width"], options["height"], options["fps"],
        expected_model=options.get("model"), color_options=options.get("color", {}),
    )


def uvc(*, options):
    from .uvc import UvcCamera

    return UvcCamera(
        options["serial"], options.get("device"),
        options["width"], options["height"], options["fps"],
        model=options.get("model"),
    )


def synthetic(*, options):
    from .synthetic import SyntheticCamera

    return SyntheticCamera(**{key: options[key] for key in ("serial", "width", "height", "fps")})
