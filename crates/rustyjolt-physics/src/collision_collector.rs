// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

use crate::*;
use rustyjolt_core::quick_sort;
use rustyjolt_math::std_max;
use std::marker::PhantomData;

/// The range of the early out fraction of a kind of query. C++ passes it as `TraitsType`.
pub trait CollisionCollectorTraits {
    /// Accepts every hit.
    const INITIAL_EARLY_OUT_FRACTION: f32;
    /// No hit can be better than this.
    const SHOULD_EARLY_OUT_FRACTION: f32;
}

/// For `CastRay`: the early out fraction is the fraction along the ray.
#[derive(Clone, Copy, Debug)]
pub struct CollisionCollectorTraitsCastRay;

impl CollisionCollectorTraits for CollisionCollectorTraitsCastRay {
    const INITIAL_EARLY_OUT_FRACTION: f32 = 1.0 + f32::EPSILON;
    const SHOULD_EARLY_OUT_FRACTION: f32 = 0.0;
}

/// For `CastShape`: the fraction along the cast, or minus the penetration depth when the shapes collide at the start.
#[derive(Clone, Copy, Debug)]
pub struct CollisionCollectorTraitsCastShape;

impl CollisionCollectorTraits for CollisionCollectorTraitsCastShape {
    const INITIAL_EARLY_OUT_FRACTION: f32 = 1.0 + f32::EPSILON;
    const SHOULD_EARLY_OUT_FRACTION: f32 = -f32::MAX;
}

/// For `CollideShape`: minus the penetration depth.
#[derive(Clone, Copy, Debug)]
pub struct CollisionCollectorTraitsCollideShape;

impl CollisionCollectorTraits for CollisionCollectorTraitsCollideShape {
    const INITIAL_EARLY_OUT_FRACTION: f32 = f32::MAX;
    const SHOULD_EARLY_OUT_FRACTION: f32 = -f32::MAX;
}

/// For `CollidePoint`.
pub type CollisionCollectorTraitsCollidePoint = CollisionCollectorTraitsCollideShape;

/// Receives the hits of `CastRay`.
pub type CastRayCollector<'a> = dyn CollisionCollector<RayCastResult, CollisionCollectorTraitsCastRay> + 'a;
/// Receives the hits of `CastShape`.
pub type CastShapeCollector<'a> = dyn CollisionCollector<ShapeCastResult, CollisionCollectorTraitsCastShape> + 'a;
/// Receives the hits of `CollidePoint`.
pub type CollidePointCollector<'a> =
    dyn CollisionCollector<CollidePointResult, CollisionCollectorTraitsCollidePoint> + 'a;
/// Receives the hits of `CollideShape`.
pub type CollideShapeCollector<'a> =
    dyn CollisionCollector<CollideShapeResult, CollisionCollectorTraitsCollideShape> + 'a;
/// Receives the leaf shapes of `CollectTransformedShapes`.
pub type TransformedShapeCollector<'a> =
    dyn CollisionCollector<TransformedShape, CollisionCollectorTraitsCollideShape> + 'a;

/// Receives the bodies with a bounding box that a ray hits.
pub type RayCastBodyCollector<'a> = dyn CollisionCollector<BroadPhaseCastResult, CollisionCollectorTraitsCastRay> + 'a;
/// Receives the bodies with a bounding box that a moving box hits.
pub type CastShapeBodyCollector<'a> =
    dyn CollisionCollector<BroadPhaseCastResult, CollisionCollectorTraitsCastShape> + 'a;
/// Receives the bodies with a bounding box that overlaps a shape.
pub type CollideShapeBodyCollector<'a> = dyn CollisionCollector<BodyID, CollisionCollectorTraitsCollideShape> + 'a;
/// Receives the pairs of bodies with bounding boxes that overlap.
pub type BodyPairCollector<'a> = dyn CollisionCollector<BodyPair, CollisionCollectorTraitsCollideShape> + 'a;

/// A result that the collectors can compare.
pub trait CollisionResult {
    /// A smaller fraction is a better hit.
    fn get_early_out_fraction(&self) -> f32;
}

/// Receives the hits of a collision query. `R` is the result and `T` the kind of query.
///
/// An implementation stores the early out fraction, which starts at [`T::INITIAL_EARLY_OUT_FRACTION`]. A collector that
/// passes its hits to another one starts with the fraction of that one, and gives it the context.
///
/// [`T::INITIAL_EARLY_OUT_FRACTION`]: CollisionCollectorTraits::INITIAL_EARLY_OUT_FRACTION
pub trait CollisionCollector<R, T: CollisionCollectorTraits> {
    /// The query can skip everything that is not better than this fraction.
    fn get_early_out_fraction(&self) -> f32;

    /// Replaces the early out fraction, also by a higher one.
    fn reset_early_out_fraction(&mut self, fraction: f32);

    /// Sets the shape that is tested now. The collector keeps a copy, because it lives longer than the shape.
    ///
    /// The collectors of this crate keep it without [`TransformedShape::shape`]: a clone of an `Arc` that all threads use
    /// is slow. A collector that needs the shape must keep its own clone.
    fn set_context(&mut self, context: Option<&TransformedShape>);

    /// The shape that is tested now, `None` when the query is not for a [`TransformedShape`].
    fn get_context(&self) -> Option<&TransformedShape>;

    /// Called for each hit.
    fn add_hit(&mut self, result: &R);

    /// Makes the collector ready for the next query.
    fn reset(&mut self) {
        self.reset_early_out_fraction(T::INITIAL_EARLY_OUT_FRACTION);
    }

    /// Called by `NarrowPhaseQuery` before the hits of a body, while the body is locked.
    fn on_body(&mut self, _body: BodyRef) {}

    /// Called by `NarrowPhaseQuery` after all hits of a body.
    fn on_body_end(&mut self) {}

    /// Gives the collector a value of the user.
    fn set_user_data(&mut self, _user_data: u64) {}

    /// Lowers the early out fraction.
    fn update_early_out_fraction(&mut self, fraction: f32) {
        debug_assert!(fraction <= self.get_early_out_fraction());
        self.reset_early_out_fraction(fraction);
    }

    /// Stops the query as soon as possible. Call it in [`add_hit`](Self::add_hit) when the hit is good enough.
    fn force_early_out(&mut self) {
        self.reset_early_out_fraction(T::SHOULD_EARLY_OUT_FRACTION);
    }

    /// If the query must stop, because the collector accepts no more hits.
    fn should_early_out(&self) -> bool {
        self.get_early_out_fraction() <= T::SHOULD_EARLY_OUT_FRACTION
    }

    /// The early out fraction, but more than zero. For casts of shapes, where negative values are penetrations.
    fn get_positive_early_out_fraction(&self) -> f32 {
        std_max(f32::MIN_POSITIVE, self.get_early_out_fraction())
    }
}

/// Defines a collector with an early out fraction.
macro_rules! collector {
    ($(#[$doc:meta])* $name:ident { $($(#[$field_doc:meta])* $vis:vis $field:ident: $type:ty = $value:expr),* }) => {
        $(#[$doc])*
        #[derive(Clone, Debug)]
        pub struct $name<R, T> {
            $($(#[$field_doc])* $vis $field: $type,)*
            early_out_fraction: f32,
            context: Option<TransformedShape>,
            traits: PhantomData<T>,
        }

        impl<R, T: CollisionCollectorTraits> Default for $name<R, T> {
            fn default() -> Self {
                Self {
                    $($field: $value,)*
                    early_out_fraction: T::INITIAL_EARLY_OUT_FRACTION,
                    context: None,
                    traits: PhantomData,
                }
            }
        }
    };
}

/// The functions of the trait that are the same in all collectors here.
macro_rules! state {
    () => {
        fn get_early_out_fraction(&self) -> f32 {
            self.early_out_fraction
        }

        fn reset_early_out_fraction(&mut self, fraction: f32) {
            self.early_out_fraction = fraction;
        }

        fn set_context(&mut self, context: Option<&TransformedShape>) {
            self.context = context.map(|context| TransformedShape { shape: None, ..*context });
        }

        fn get_context(&self) -> Option<&TransformedShape> {
            self.context.as_ref()
        }
    };
}

/// Implements `sort` and `had_hit` for a collector with a list of hits.
macro_rules! hits {
    ($name:ident) => {
        impl<R, T> $name<R, T> {
            /// Puts the best hits first. Equal hits get the order of C++.
            pub fn sort(&mut self)
            where
                R: CollisionResult + Clone,
            {
                quick_sort(&mut self.hits, |a, b| a.get_early_out_fraction() < b.get_early_out_fraction());
            }

            /// If there was a hit.
            pub fn had_hit(&self) -> bool {
                !self.hits.is_empty()
            }
        }
    };
}

/// Implements `had_hit` for a collector with one hit.
macro_rules! hit {
    ($name:ident) => {
        impl<R, T> $name<R, T> {
            /// If there was a hit.
            pub fn had_hit(&self) -> bool {
                self.hit.is_some()
            }
        }
    };
}

collector! {
    /// Collects all hits.
    AllHitCollisionCollector {
        /// The hits, in the order in which they were found.
        pub hits: Vec<R> = Vec::new()
    }
}
hits!(AllHitCollisionCollector);

impl<R: Clone, T: CollisionCollectorTraits> CollisionCollector<R, T> for AllHitCollisionCollector<R, T> {
    state!();

    fn reset(&mut self) {
        self.early_out_fraction = T::INITIAL_EARLY_OUT_FRACTION;
        self.hits.clear();
    }

    fn add_hit(&mut self, result: &R) {
        self.hits.push(result.clone());
    }
}

collector! {
    /// Collects the closest or deepest hit; the first one when several are equal.
    ClosestHitCollisionCollector {
        /// The best hit.
        pub hit: Option<R> = None
    }
}
hit!(ClosestHitCollisionCollector);

impl<R: CollisionResult + Clone, T: CollisionCollectorTraits> CollisionCollector<R, T>
    for ClosestHitCollisionCollector<R, T>
{
    state!();

    fn reset(&mut self) {
        self.early_out_fraction = T::INITIAL_EARLY_OUT_FRACTION;
        self.hit = None;
    }

    fn add_hit(&mut self, result: &R) {
        let early_out = result.get_early_out_fraction();
        if self.hit.as_ref().is_none_or(|hit| early_out < hit.get_early_out_fraction()) {
            self.update_early_out_fraction(early_out);
            self.hit = Some(result.clone());
        }
    }
}

collector! {
    /// Collects the closest or deepest hit of each body; the first one when several are equal.
    ClosestHitPerBodyCollisionCollector {
        /// The best hits, in the order of the bodies.
        pub hits: Vec<R> = Vec::new(),
        previous_early_out_fraction: f32 = -f32::MAX,
        had_hit: bool = false
    }
}
hits!(ClosestHitPerBodyCollisionCollector);

impl<R: CollisionResult + Clone, T: CollisionCollectorTraits> CollisionCollector<R, T>
    for ClosestHitPerBodyCollisionCollector<R, T>
{
    state!();

    fn reset(&mut self) {
        self.early_out_fraction = T::INITIAL_EARLY_OUT_FRACTION;
        self.hits.clear();
        self.had_hit = false;
    }

    fn on_body(&mut self, _body: BodyRef) {
        self.previous_early_out_fraction = self.early_out_fraction;
    }

    fn add_hit(&mut self, result: &R) {
        let early_out = result.get_early_out_fraction();
        if !self.had_hit || early_out < self.early_out_fraction {
            // Avoids work for other hits of this body
            self.update_early_out_fraction(early_out);
            if self.had_hit {
                self.hits.pop();
            }
            self.hits.push(result.clone());
            self.had_hit = true;
        }
    }

    fn on_body_end(&mut self) {
        if self.had_hit {
            // The next body can have a hit at any distance
            debug_assert!(self.previous_early_out_fraction != -f32::MAX, "on_body was not called");
            self.early_out_fraction = self.previous_early_out_fraction;
            self.had_hit = false;
        }
        if cfg!(debug_assertions) {
            self.previous_early_out_fraction = -f32::MAX;
        }
    }
}

collector! {
    /// Collects the first hit that is found and stops the query.
    AnyHitCollisionCollector {
        /// The hit.
        pub hit: Option<R> = None
    }
}
hit!(AnyHitCollisionCollector);

impl<R: Clone, T: CollisionCollectorTraits> CollisionCollector<R, T> for AnyHitCollisionCollector<R, T> {
    state!();

    fn reset(&mut self) {
        self.early_out_fraction = T::INITIAL_EARLY_OUT_FRACTION;
        self.hit = None;
    }

    fn add_hit(&mut self, result: &R) {
        // C++ asserts that there is one call. A mutable compound shape makes more, for valid input, and the last one stays
        self.early_out_fraction = T::SHOULD_EARLY_OUT_FRACTION;
        self.hit = Some(result.clone());
    }
}
