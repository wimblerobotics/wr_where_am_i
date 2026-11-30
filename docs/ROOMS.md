# Room names (optional)

Without a rooms file the guesses are coordinates only. With one, each guess, rival and
operator question also names the room, so "Place 1: kitchen" can be checked at a glance.

Set `rooms_file` to a JSON file of axis-aligned boxes in the map frame (metres):

```json
{
  "rooms": [
    {"name": "kitchen", "bounds": {"x_min": 0.0, "x_max": 4.2, "y_min": 0.0, "y_max": 3.8}},
    {"name": "hall",    "bounds": {"x_min": 4.2, "x_max": 9.0, "y_min": 1.2, "y_max": 2.6}},
    {"name": "closet",  "bounds": {"x_min": 3.6, "x_max": 4.2, "y_min": 3.0, "y_max": 3.8}}
  ]
}
```

- Boxes may overlap. A point gets the **smallest** box that contains it, so a closet
  inside a bedroom box is named "closet". An L-shaped room can be two boxes with the same
  name.
- A point in no box gets `''`, which questions show as "unnamed area".
- Other keys in the file, and other keys in each room, are ignored. You can keep doors,
  descriptions or anything else there.

To get coordinates, hover the corners in RViz with "Publish Point" and read
`/clicked_point`:

```bash
ros2 topic echo /clicked_point --field point
```

`examples/rooms.example.json` is a starting point.
