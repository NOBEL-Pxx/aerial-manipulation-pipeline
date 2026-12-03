"""Fixed first-touch groups and doses for the contact-boundary pilot."""

DOSES = (-.166, -.154, -.142, -.130, -.118, -.106, 0.,
         .106, .118, .130, .142, .154, .166)

# Columns are yaw rotation about the object and normal component added to the
# robot's pre-contact world velocity. Group names also encode the split.
GROUPS = {
    "train_center": (0., -.003),
    "train_yaw_minus": (-2., -.003),
    "train_yaw_plus": (2., -.003),
    "train_speed_minus": (0., -.006),
    "train_speed_plus": (0., 0.),
    "test_minus_minus": (-2., -.006),
    "test_minus_plus": (-2., 0.),
    "test_plus_minus": (2., -.006),
    "test_plus_plus": (2., 0.),
}


def split(group):
    return group.split("_", 1)[0]
