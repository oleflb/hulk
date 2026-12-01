use super::{FieldDimensions, Settings, ViewerData, convert_point};
use crate::panels::field_markings;
use bevy::{
    asset::RenderAssetUsages,
    mesh::{Indices, PrimitiveTopology},
    prelude::*,
};
use coordinate_systems::Field;
use linear_algebra::Point2;
use types::field_dimensions::{Half, Side};

#[derive(Component)]
pub(super) struct FieldPlane;

#[derive(Component)]
pub(super) struct FieldMarkings;

pub(super) fn setup(
    mut commands: Commands,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
) {
    let field_material = materials.add(StandardMaterial {
        base_color: Color::srgb(0.04, 0.34, 0.13),
        perceptual_roughness: 0.95,
        ..default()
    });
    let markings_material = materials.add(StandardMaterial {
        base_color: Color::WHITE,
        unlit: true,
        cull_mode: None,
        ..default()
    });
    commands.spawn((
        FieldPlane,
        Mesh3d(meshes.add(field_mesh())),
        MeshMaterial3d(field_material),
        Transform::default(),
    ));
    let axis_length = 0.45;
    let axis_radius = 0.025;
    let axis_mesh = meshes.add(Cylinder::new(axis_radius, axis_length));
    // Lift the marker just above the white halfway line.
    let origin = Vec3::Y * (FieldMarkingMesh::HEIGHT + axis_radius + 0.005);
    commands
        .spawn((
            FieldMarkings,
            Mesh3d(meshes.add(field_markings_mesh(&FieldDimensions::SPL_2025))),
            MeshMaterial3d(markings_material),
            Transform::default(),
        ))
        .with_children(|markings| {
            for (field_axis, color) in [
                ([1.0, 0.0, 0.0], Color::srgb(1.0, 0.1, 0.1)),
                ([0.0, 1.0, 0.0], Color::srgb(0.2, 1.0, 0.1)),
                ([0.0, 0.0, 1.0], Color::srgb(0.1, 0.45, 1.0)),
            ] {
                let direction = convert_point(field_axis);
                markings.spawn((
                    Mesh3d(axis_mesh.clone()),
                    MeshMaterial3d(materials.add(StandardMaterial {
                        base_color: color,
                        unlit: true,
                        ..default()
                    })),
                    Transform::from_translation(origin + direction * (axis_length / 2.0))
                        .with_rotation(Quat::from_rotation_arc(Vec3::Y, direction)),
                ));
            }
        });
}

type FieldEntities = Or<(With<FieldPlane>, With<FieldMarkings>)>;

pub(super) fn update(
    data: Res<ViewerData>,
    settings: Res<Settings>,
    mut plane: Single<&mut Transform, With<FieldPlane>>,
    markings: Single<&Mesh3d, With<FieldMarkings>>,
    mut visibility: Query<&mut Visibility, FieldEntities>,
    mut meshes: ResMut<Assets<Mesh>>,
    mut rendered: Local<Option<ros_z::pubsub::PublicationId>>,
) {
    let visible = if settings.field {
        Visibility::Visible
    } else {
        Visibility::Hidden
    };
    for mut visibility in &mut visibility {
        *visibility = visible;
    }
    if !settings.field {
        return;
    }

    let dimensions = data
        .field_dimensions
        .as_ref()
        .map(|record| record.value)
        .unwrap_or(FieldDimensions::SPL_2025);
    let length = dimensions.length + 2.0 * dimensions.border_strip_width;
    let width = dimensions.width + 2.0 * dimensions.border_strip_width;

    plane.scale = Vec3::new(length, 1.0, width);

    let publication = data
        .field_dimensions
        .as_ref()
        .map(|record| record.publication_id);
    if *rendered == publication {
        return;
    }
    *rendered = publication;
    meshes
        .insert(markings.id(), field_markings_mesh(&dimensions))
        .expect("field markings mesh handle should be valid");
}

fn field_markings_mesh(dimensions: &FieldDimensions) -> Mesh {
    let mut mesh = FieldMarkingMesh::default();
    let line_width = dimensions.line_width.max(0.001);
    let xy = |point: Point2<Field>| [point.x(), point.y()];
    for [start, end] in field_markings::field_segments(dimensions) {
        mesh.add_segment(xy(start), xy(end), line_width);
    }
    let (center, radius, start, end) = field_markings::center_circle(dimensions);
    mesh.add_arc(xy(center), radius, start, end, line_width);

    for half in [Half::Own, Half::Opponent] {
        for [start, end] in field_markings::half_segments(dimensions, half) {
            mesh.add_segment(xy(start), xy(end), line_width);
        }
        for side in [Side::Left, Side::Right] {
            for [start, end] in field_markings::box_segments(dimensions, half, side) {
                mesh.add_segment(xy(start), xy(end), line_width);
            }
            mesh.add_disk(
                xy(dimensions.goal_post(half, side)),
                dimensions.goal_post_diameter / 2.0,
            );
            let (center, radius, start, end) = field_markings::corner_arc(dimensions, half, side);
            mesh.add_arc(xy(center), radius, start, end, line_width);
        }
    }

    mesh.finish()
}

#[derive(Default)]
struct FieldMarkingMesh {
    positions: Vec<[f32; 3]>,
    normals: Vec<[f32; 3]>,
    uvs: Vec<[f32; 2]>,
    indices: Vec<u32>,
}

impl FieldMarkingMesh {
    const HEIGHT: f32 = 0.025;

    fn add_segment(&mut self, start: [f32; 2], end: [f32; 2], width: f32) {
        let delta = [end[0] - start[0], end[1] - start[1]];
        let length = delta[0].hypot(delta[1]);
        if !length.is_finite() || length <= f32::EPSILON {
            return;
        }

        let half_width = width / 2.0;
        let perpendicular = [
            -delta[1] / length * half_width,
            delta[0] / length * half_width,
        ];
        self.add_face([
            [start[0] - perpendicular[0], start[1] - perpendicular[1]],
            [end[0] - perpendicular[0], end[1] - perpendicular[1]],
            [end[0] + perpendicular[0], end[1] + perpendicular[1]],
            [start[0] + perpendicular[0], start[1] + perpendicular[1]],
        ]);
    }

    fn add_arc(&mut self, center: [f32; 2], radius: f32, start: f32, end: f32, width: f32) {
        if !radius.is_finite() || radius <= 0.0 {
            return;
        }

        let half_width = width / 2.0;
        let inner_radius = (radius - half_width).max(0.0);
        let outer_radius = radius + half_width;
        let segments = ((radius * (end - start).abs()) / 0.05).ceil() as usize;
        let segments = segments.clamp(8, 96);

        for index in 0..segments {
            let angle0 = start + (end - start) * index as f32 / segments as f32;
            let angle1 = start + (end - start) * (index + 1) as f32 / segments as f32;
            self.add_face([
                arc_point(center, inner_radius, angle0),
                arc_point(center, inner_radius, angle1),
                arc_point(center, outer_radius, angle1),
                arc_point(center, outer_radius, angle0),
            ]);
        }
    }

    fn add_disk(&mut self, center: [f32; 2], radius: f32) {
        if !radius.is_finite() || radius <= 0.0 {
            return;
        }

        let segments = 32;
        for index in 0..segments {
            let angle0 = std::f32::consts::TAU * index as f32 / segments as f32;
            let angle1 = std::f32::consts::TAU * (index + 1) as f32 / segments as f32;
            self.add_face([
                center,
                arc_point(center, radius, angle1),
                arc_point(center, radius, angle0),
            ]);
        }
    }

    fn add_face<const N: usize>(&mut self, points: [[f32; 2]; N]) {
        if !points.iter().flatten().all(|value| value.is_finite()) {
            return;
        }
        let base = self.positions.len() as u32;
        for point in points {
            self.add_vertex(point);
        }
        for index in 2..N as u32 {
            self.indices
                .extend_from_slice(&[base, base + index - 1, base + index]);
        }
    }

    fn add_vertex(&mut self, point: [f32; 2]) {
        self.positions.push([point[0], Self::HEIGHT, -point[1]]);
        self.normals.push([0.0, 1.0, 0.0]);
        self.uvs.push([0.0, 0.0]);
    }

    fn finish(self) -> Mesh {
        let mut mesh = Mesh::new(
            PrimitiveTopology::TriangleList,
            RenderAssetUsages::RENDER_WORLD,
        );
        mesh.insert_attribute(Mesh::ATTRIBUTE_POSITION, self.positions);
        mesh.insert_attribute(Mesh::ATTRIBUTE_NORMAL, self.normals);
        mesh.insert_attribute(Mesh::ATTRIBUTE_UV_0, self.uvs);
        mesh.insert_indices(Indices::U32(self.indices));
        mesh
    }
}

fn arc_point(center: [f32; 2], radius: f32, angle: f32) -> [f32; 2] {
    [
        center[0] + radius * angle.cos(),
        center[1] + radius * angle.sin(),
    ]
}

fn field_mesh() -> Mesh {
    let mut mesh = Plane3d::default().mesh().size(1.0, 1.0).build();
    mesh.asset_usage = RenderAssetUsages::RENDER_WORLD;
    mesh
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn markings_stay_finite_with_corners_and_invalid_dimensions() {
        for dimensions in [
            FieldDimensions::SPL_2025,
            FieldDimensions {
                corner_arc_radius: 0.5,
                ..FieldDimensions::SPL_2025
            },
            FieldDimensions {
                length: f32::NAN,
                corner_arc_radius: f32::INFINITY,
                ..FieldDimensions::SPL_2025
            },
        ] {
            let mesh = field_markings_mesh(&dimensions);
            let positions = mesh
                .attribute(Mesh::ATTRIBUTE_POSITION)
                .unwrap()
                .as_float3()
                .unwrap();
            assert!(!positions.is_empty());
            assert!(positions.iter().flatten().all(|value| value.is_finite()));
        }
    }
}
