// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! The data of a contact for the solver. See `ContactConstraint` in `ContactConstraintManager.h`.

use crate::{BodyID, Lanes};
use rustyjolt_core::sync::{AtomicU32, Ordering::Relaxed};

/// Four numbers, aligned for SIMD.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
#[repr(C, align(16))]
#[allow(missing_docs)]
pub struct Quad(pub [f32; 4]);

impl From<Quad> for Lanes {
    #[inline(always)]
    fn from(q: Quad) -> Self {
        let [x, y, z, w] = q.0;
        Self::new(x, y, z, w)
    }
}

impl From<Lanes> for Quad {
    #[inline(always)]
    fn from(v: Lanes) -> Self {
        Self(v.to_array())
    }
}

/// One axis of a contact constraint. C++ calls it `ContactConstraintPart`.
#[derive(Clone, Copy, Debug, Default)]
#[repr(C)]
pub struct ContactPart {
    /// `r1 x axis` (in C++ `(r1 + u) x axis`). W is the effective mass.
    pub r1: Quad,
    /// `r2 x axis`. W is the bias.
    pub r2: Quad,
    /// The inverse inertia of body 1 times `r1 x axis`.
    pub i1: Quad,
    /// The inverse inertia of body 2 times `r2 x axis`.
    pub i2: Quad,
}

/// The friction around the normal.
#[derive(Clone, Copy, Debug, Default)]
#[repr(C)]
#[allow(missing_docs)]
pub struct AngularPart {
    pub i1: Quad,
    pub i2: Quad,
    pub effective_mass: f32,
    pub bias: f32,
}

/// The impulses: friction 1, the 4 points, friction 2, angular friction, not used. The solver has them in its own
/// memory.
pub type Lambdas = [f32; 8];

// The places in `Lambdas`. The two frictions are apart, or LLVM packs both in one vector, which is slower
pub(crate) const FRICTION1: usize = 0;
pub(crate) const POINTS: usize = 1;
pub(crate) const FRICTION2: usize = 5;
pub(crate) const ANGULAR_FRICTION: usize = 6;

// The parameters for the motion types of the two bodies, as the template arguments of C++
pub(crate) const STATIC: u8 = 0;
pub(crate) const KINEMATIC: u8 = 1;
pub(crate) const DYNAMIC: u8 = 2;

/// Calls a function with the motion types of a contact as parameters.
macro_rules! dispatch {
    ($kind:expr, $f:ident($($arg:expr),*)) => {
        match $kind {
            2 => $f::<STATIC, DYNAMIC>($($arg),*),
            5 => $f::<KINEMATIC, DYNAMIC>($($arg),*),
            6 => $f::<DYNAMIC, STATIC>($($arg),*),
            7 => $f::<DYNAMIC, KINEMATIC>($($arg),*),
            8 => $f::<DYNAMIC, DYNAMIC>($($arg),*),
            _ => unreachable!("a contact without a dynamic body"),
        }
    };
}
pub(crate) use dispatch;

/// A contact. After it was made it does not change and is never copied. The position phase needs only the first 160
/// bytes.
#[derive(Debug, Default)]
#[repr(C, align(16))]
pub struct Contact {
    /// Body 1.
    pub body1: BodyID,
    /// Body 2. Its ID is higher.
    pub body2: BodyID,
    /// The motion type of body 1 times 3, plus that of body 2.
    pub kind: u8,
    /// The number of points, at most 4.
    pub num_points: u8,
    /// [`EAllowedDOFs`](crate::EAllowedDOFs) of body 1.
    pub dofs1: u8,
    /// [`EAllowedDOFs`](crate::EAllowedDOFs) of body 2.
    pub dofs2: u8,
    /// The place of the manifold in the cache.
    pub handle: u32,
    /// The normal. W is 0.
    pub normal: Quad,
    /// With the scale of the settings.
    pub inv_mass1: f32,
    /// With the scale of the settings.
    pub inv_mass2: f32,
    /// See [`ContactSettings::inv_inertia_scale1`](crate::ContactSettings::inv_inertia_scale1).
    pub inv_inertia_scale1: f32,
    /// See [`ContactSettings::inv_inertia_scale2`](crate::ContactSettings::inv_inertia_scale2).
    pub inv_inertia_scale2: f32,
    /// The combined friction.
    pub friction: f32,
    /// Bits 0, 1 and 2: `friction1`, `friction2` and `angular_friction` are active. And [`Self::REPORT_SOLVED`].
    pub flags: u32,
    /// The hash of the key of the manifold, for a fixed order.
    pub sort_key: [u32; 2],
    /// The points in the space of body 1 and 2: X, Y and Z of the 4 points.
    pub local_points: [[Quad; 3]; 2],
    /// The first friction direction.
    pub tangent1: Quad,
    /// The second friction direction.
    pub tangent2: Quad,
    /// Friction along `tangent1`.
    pub friction1: ContactPart,
    /// Friction along `tangent2`.
    pub friction2: ContactPart,
    /// Friction around the normal.
    pub angular_friction: AngularPart,
    /// The distance of each point to the friction point.
    pub distances: Quad,
    /// The points along the normal.
    pub points: [ContactPart; 4],
    /// The impulses for the warm start.
    pub lambdas: Lambdas,
}

#[cfg(not(loom))]
const _: () = assert!(size_of::<Contact>() == 672 && std::mem::offset_of!(Contact, tangent1) == 160);

impl Contact {
    /// The flag for [`ContactSettings::report_contact_solved`](crate::ContactSettings::report_contact_solved).
    pub const REPORT_SOLVED: u32 = 1 << 31;
}

/// The contacts that a job found. The memory of the last step is used again without a reset, because a contact is large.
#[derive(Debug, Default)]
pub struct ContactList {
    contacts: Vec<Contact>,
    len: usize,
}

impl ContactList {
    /// The number of contacts.
    #[allow(clippy::len_without_is_empty)]
    pub fn len(&self) -> usize {
        self.len
    }

    /// Removes the contacts but keeps their memory.
    pub fn clear(&mut self) {
        self.len = 0;
    }

    /// Adds a contact and returns it. It has old values: the caller sets all that the solver reads.
    pub(crate) fn add(&mut self) -> &mut Contact {
        if self.len == self.contacts.len() {
            self.contacts.push(Contact::default());
        }
        self.len += 1;
        &mut self.contacts[self.len - 1]
    }
}

/// The contacts of a step after they were all found. A contact is known by its handle, or before
/// [`Contacts::indices_to_handles`] by its index.
#[derive(Default)]
pub struct Contacts {
    /// By job.
    lists: Vec<ContactList>,
    handles: Vec<u32>,
}

impl Contacts {
    /// The bits of a handle for the place in the list of a job. The higher bits are the number of the job.
    pub const SLOT_BITS: u32 = 27;

    /// `handles` gives the handle for each index.
    pub fn new(lists: Vec<ContactList>, handles: Vec<u32>) -> Self {
        Self { lists, handles }
    }

    /// Gives the memory back.
    pub fn into_parts(self) -> (Vec<ContactList>, Vec<u32>) {
        (self.lists, self.handles)
    }

    /// The number of contacts. C++ calls it `GetNumConstraints`.
    pub fn len(&self) -> u32 {
        self.handles.len() as u32
    }

    /// If there are no contacts.
    pub fn is_empty(&self) -> bool {
        self.handles.is_empty()
    }

    /// A contact.
    pub fn get(&self, handle: u32) -> &Contact {
        &self.lists[(handle >> Self::SLOT_BITS) as usize].contacts[(handle & ((1 << Self::SLOT_BITS) - 1)) as usize]
    }

    /// Changes the indices of an island into handles. C++ calls it `ConstraintIdxToConstraintOffset`.
    pub fn indices_to_handles(&self, contacts: &[AtomicU32]) {
        for contact in contacts {
            contact.store(self.handles[contact.load(Relaxed) as usize], Relaxed);
        }
    }
}
