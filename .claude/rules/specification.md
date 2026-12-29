# Specification

`docs/specification/<chapter>-<name>.md` defines how this package is implemented. Somebody who has
only these documents must be able to write it again, one chapter at a time, independently of the
others. Chapter 1 lists the chapters, the files each one owns, and what it needs from the others.

- Before changing code, read the chapter that owns the file.
- A change of behaviour, interface, parameter, topic, log text, build target or test case changes its
  chapter in the same commit. So does a new constraint or workaround: write down the reason (*Why*).
- A chapter shows its headers in full. After changing a header, copy it into the chapter again.
- If code and specification disagree, do not guess which is right: find out, then fix the other one.
- A new part gets a new chapter, or a place in an existing one, and a line in the table of chapter 1.
  Numbers have two digits (`09-launch-and-fusion.md`), and existing ones are not reused.
- Each chapter says what it owns, what it needs, the interface, the behaviour with its limits and
  failures, and how to check that it is done (*Acceptance*).
- Refactoring that changes none of this needs no change here.
