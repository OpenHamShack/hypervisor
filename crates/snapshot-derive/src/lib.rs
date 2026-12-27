//! Field codec for our device models. No object representation or addresses
//! are copied. Every field participates unless explicitly marked `binding`.
use proc_macro::TokenStream;
use quote::{format_ident, quote};
use syn::{Data, DeriveInput, Fields, parse_macro_input};

#[proc_macro_derive(State, attributes(snapshot))]
pub fn derive(input: TokenStream) -> TokenStream {
    let input = parse_macro_input!(input as DeriveInput);
    let name = &input.ident;
    let mut generics = input.generics.clone();
    for parameter in generics.type_params_mut() {
        parameter.bounds.push(syn::parse_quote!(::hv_core::snapshot::State));
    }
    let (ig, tg, wc) = generics.split_for_impl();
    let mut version = None;
    for a in &input.attrs {
        if a.path().is_ident("snapshot") {
            a.parse_nested_meta(|m| {
                if m.path.is_ident("version") {
                    version = Some(m.value()?.parse::<syn::LitInt>()?);
                    Ok(())
                } else {
                    Err(m.error("expected version = N"))
                }
            })
            .unwrap();
        }
    }
    let Some(version) = version else {
        return syn::Error::new_spanned(name, "snapshot requires an explicit version")
            .to_compile_error()
            .into();
    };
    let binding = |f: &syn::Field| {
        f.attrs.iter().any(|a| {
            a.path().is_ident("snapshot")
                && a.meta
                    .require_list()
                    .is_ok_and(|l| l.tokens.to_string() == "binding")
        })
    };
    let (save, load, read) = match &input.data {
        Data::Struct(s) => {
            let mut saves = vec![];
            let mut loads = vec![];
            let mut reads = vec![];
            let mut bound = false;
            for (i, f) in s.fields.iter().enumerate() {
                let member = f.ident.as_ref().map(|n| quote!(#n)).unwrap_or_else(|| {
                    let i = syn::Index::from(i);
                    quote!(#i)
                });
                let cfg: Vec<_> = f
                    .attrs
                    .iter()
                    .filter(|a| a.path().is_ident("cfg"))
                    .collect();
                if binding(f) {
                    bound = true;
                    continue;
                }
                saves.push(quote!(#(#cfg)* ::hv_core::snapshot::State::save(&self.#member, w)?;));
                loads.push(
                    quote!(#(#cfg)* ::hv_core::snapshot::State::load(&mut self.#member, r)?;),
                );
                reads.push(quote!(#(#cfg)* #member: ::hv_core::snapshot::State::read(r)?));
            }
            let read = if bound {
                quote!(Err(concat!("snapshot object needs fresh host bindings: ", stringify!(#name))))
            } else {
                match &s.fields {
                    Fields::Named(_) => quote!(Ok(Self { #(#reads),* })),
                    Fields::Unit => quote!(Ok(Self)),
                    _ => {
                        return syn::Error::new_spanned(name, "tuple structs unsupported")
                            .to_compile_error()
                            .into();
                    }
                }
            };
            (quote!(#(#saves)*), quote!(#(#loads)*), read)
        }
        Data::Enum(e) => {
            let mut saves = vec![];
            let mut reads = vec![];
            for (i, v) in e.variants.iter().enumerate() {
                let n = &v.ident;
                let tag = i as u32;
                let vars: Vec<_> = v
                    .fields
                    .iter()
                    .enumerate()
                    .map(|(i, f)| f.ident.clone().unwrap_or_else(|| format_ident!("v{i}")))
                    .collect();
                let pattern = match &v.fields {
                    Fields::Named(_) => quote!({#(#vars),*}),
                    Fields::Unnamed(_) => quote!((#(#vars),*)),
                    Fields::Unit => quote!(),
                };
                let readvars: Vec<_> = vars
                    .iter()
                    .map(|n| quote!(let #n=::hv_core::snapshot::State::read(r)?;))
                    .collect();
                saves.push(quote!(Self::#n #pattern => {::hv_core::snapshot::State::save(&#tag,w)?; #(::hv_core::snapshot::State::save(#vars,w)?;)*}));
                reads.push(quote!(#tag => {#(#readvars)* Ok(Self::#n #pattern)}));
            }
            (
                quote!(match self {#(#saves),*}),
                quote!(*self=Self::read_fields(r)?;),
                quote!(match <u32 as ::hv_core::snapshot::State>::read(r)? {#(#reads),*, _=>Err("unknown snapshot enum tag")}),
            )
        }
        _ => {
            return syn::Error::new_spanned(name, "unions unsupported")
                .to_compile_error()
                .into();
        }
    };
    quote! {
        impl #ig #name #tg #wc {
            fn read_fields(r:&mut dyn ::hv_core::snapshot::Read)->::hv_core::snapshot::Result<Self> {#read}
        }
        impl #ig ::hv_core::snapshot::State for #name #tg #wc {
            fn save(&self,w:&mut dyn ::hv_core::snapshot::Write)->::hv_core::snapshot::Result<()> {
                ::hv_core::snapshot::State::save(&(#version as u32),w)?;
                #save Ok(())
            }
            fn load(&mut self,r:&mut dyn ::hv_core::snapshot::Read)->::hv_core::snapshot::Result<()> {
                ::hv_core::snapshot::version(r,#version)?;
                #load Ok(())
            }
            fn read(r:&mut dyn ::hv_core::snapshot::Read)->::hv_core::snapshot::Result<Self> {
                ::hv_core::snapshot::version(r,#version)?;
                Self::read_fields(r)
            }
        }
    }.into()
}
