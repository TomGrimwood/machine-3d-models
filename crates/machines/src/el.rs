//! A small MJCF element tree.

use std::fmt::Write as _;


/// An XML element.
#[derive(Clone, Debug, Default)]
pub struct El {
    pub tag: String,
    pub attrs: Vec<(String, String)>,
    pub children: Vec<El>,
}

impl El {
    #[must_use]
    pub fn new(tag: &str) -> Self {
        Self { tag: tag.to_owned(), ..Self::default() }
    }

    #[must_use]
    pub fn with(mut self, key: &str, value: impl Into<String>) -> Self {
        self.attrs.push((key.to_owned(), value.into()));
        self
    }

    /// Set an attribute, replacing any it has.
    pub fn set(&mut self, key: &str, value: impl Into<String>) {
        let value = value.into();
        match self.attrs.iter_mut().find(|(k, _)| k == key) {
            Some(entry) => entry.1 = value,
            None => self.attrs.push((key.to_owned(), value)),
        }
    }

    /// With `child` added.
    #[must_use]
    pub fn child_el(mut self, child: Self) -> Self {
        self.children.push(child);
        self
    }

    #[must_use]
    pub fn attr(&self, key: &str) -> Option<&str> {
        self.attrs.iter().find(|(k, _)| k == key).map(|(_, v)| v.as_str())
    }

    #[must_use]
    pub fn child(&self, tag: &str) -> Option<&Self> {
        self.children.iter().find(|c| c.tag == tag)
    }

    /// The child `tag`, added before the first of `before` if it is missing.
    pub fn section(&mut self, tag: &str, before: &str) -> &mut Self {
        let index = self.children.iter().position(|c| c.tag == tag).unwrap_or_else(|| {
            let at = self.children.iter().position(|c| c.tag == before).unwrap_or(self.children.len());
            self.children.insert(at, Self::new(tag));
            at
        });
        &mut self.children[index]
    }

    /// Prefix every name but those `keep` passes, and every reference to one.
    pub fn namespace(&mut self, prefix: &str, keep: &dyn Fn(&str) -> bool) {
        let mut names = std::collections::HashSet::new();
        self.collect_names(&mut names);
        names.retain(|n| !keep(n));
        self.rename(prefix, &names);
    }

    fn collect_names(&self, out: &mut std::collections::HashSet<String>) {
        if self.tag != "mujoco" {
            if let Some(name) = self.attr("name") {
                out.insert(name.to_owned());
            }
            if self.tag == "default"
                && let Some(class) = self.attr("class") {
                    out.insert(class.to_owned());
                }
        }
        for child in &self.children {
            child.collect_names(out);
        }
    }

    fn rename(&mut self, prefix: &str, names: &std::collections::HashSet<String>) {
        const REFERENCES: [&str; 16] = [
            "name", "class", "childclass", "mesh", "material", "texture", "joint", "joint1", "joint2", "site",
            "site1", "site2", "body1", "body2", "objname", "tendon",
        ];
        if self.tag != "mujoco" {
            for (key, value) in &mut self.attrs {
                if REFERENCES.contains(&key.as_str()) && names.contains(value.as_str()) {
                    *value = format!("{prefix}{value}");
                }
            }
        }
        for child in &mut self.children {
            child.rename(prefix, names);
        }
    }

    /// As XML text, indented.
    pub fn write(&self, out: &mut String, depth: usize) {
        let pad = "  ".repeat(depth);
        let _ = write!(out, "{pad}<{}", self.tag);
        for (key, value) in &self.attrs {
            let value = value.replace('&', "&amp;").replace('<', "&lt;").replace('"', "&quot;");
            let _ = write!(out, " {key}=\"{value}\"");
        }
        if self.children.is_empty() {
            out.push_str("/>\n");
            return;
        }
        out.push_str(">\n");
        for child in &self.children {
            child.write(out, depth + 1);
        }
        let _ = writeln!(out, "{pad}</{}>", self.tag);
    }
}
