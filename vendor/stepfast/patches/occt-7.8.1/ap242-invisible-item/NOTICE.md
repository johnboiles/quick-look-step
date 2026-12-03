# Local OCCT modification

This patch modifies Open CASCADE Technology 7.8.1, published by Open Cascade SAS
and its contributors. It retains the source files' copyright and licensing
headers. The original source archive remains byte-identical:
`7321af48c34dc253bf8aae3f0430e8cb10976961d534d8509e72516978aa82f5`.

The modification was prepared for STEPfast on 2026-10-02. It changes only
`src/StepVisual/StepVisual_InvisibleItem.cxx` and `.hxx`. Existing SELECT cases
1/2/3 remain unchanged. Case4 adds `DraughtingCallout`; case5 adds general
`Representation`, after the existing specific `PresentationRepresentation`
case. Two nonvirtual typed accessors are added without changing object state.
Exact original and modified hashes are in `manifest.json`; `select.patch`
reconstructs the modified source from the original archive.

Revision `v2-notices` adds a dated STEPfast modification comment to each modified
file, retaining every byte of the earlier modified source after that prefix.
The two 2,947,060-byte preprocessed selector translation units are identical
under the recorded fresh04 compiler and flags. This is a source-notice revision;
the earlier provider build and its exact v1 source identities remain recorded.

The modified OCCT files remain under the upstream GNU Lesser General Public
License version2.1 with the OCCT exception. Unchanged copies of
`LICENSE_LGPL_21.txt` and `OCCT_LGPL_EXCEPTION.txt` accompany this patch.
This notice does not relicense the library. A distributed provider must retain
the corresponding original archive, patch, build instructions, notices, and
applicable relinking materials; these source files alone are not a complete
binary distribution or a claim of completed license obligations.

The source change repairs selected typed compatibility using the vendor's
merged AP242 schema references. It is not a certificate of complete ISO AP242
edition1 conformance. STEPfast reports unrendered annotation/PMI graphics and
unevaluated visibility/context metadata; all transferred physical BRep stays
included. See `docs/ap242-invisibility.md` for the precise evidence and limits.
